// lods.cpp - LOD sources, bone replacement and the shared vertex pool.

#include "compile/stages.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "perf.h"

namespace pulse::compile::detail {

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------

// path- and extension-stripped name
std::string FileBaseName(const std::string& s) {
    const size_t slash = s.find_last_of("/\\");
    std::string base = slash == std::string::npos ? s : s.substr(slash + 1);
    const size_t dot = base.find_last_of('.');
    return dot == std::string::npos ? base : base.substr(0, dot);
}

// case-insensitive substring test
bool ContainsNoCase(const std::string& haystack, const std::string& needle) {
    if (needle.empty() || needle.size() > haystack.size())
        return false;
    for (size_t i = 0; i + needle.size() <= haystack.size(); i++)
        if (_strnicmp(haystack.c_str() + i, needle.c_str(), needle.size()) == 0)
            return true;
    return false;
}

// FindOrCullMesh's removemesh / removemeshsubstring tests, both
// matched on the path-stripped material base name so DMX pathing is ignored
bool IsMeshRemoved(const Ctx& ctx, const ScriptLod& lod, int nMaterialID) {
    if (lod.meshRemovals.empty() && lod.meshSubstringRemovals.empty())
        return false;
    const src::MaterialTable& mats = ctx.in->mats;
    if (nMaterialID < 0 || nMaterialID >= static_cast<int>(mats.materialToTexture.size()))
        return false;
    const std::string base =
        FileBaseName(mats.textures[mats.materialToTexture[nMaterialID]].name);
    for (const LodReplacement& r : lod.meshRemovals)
        if (_stricmp(FileBaseName(r.src).c_str(), base.c_str()) == 0)
            return true;
    for (const LodReplacement& r : lod.meshSubstringRemovals)
        if (ContainsNoCase(base, r.src))
            return true;
    return false;
}

// RemoveSmallMeshes results by (source, limit). Every LOD starts from a fresh copy
// of the same unedited source, so a repeat would compute the same faces.
struct SmallMeshResult {
    const src::Source* from;
    float limit;
    std::vector<src::SrcFace> face;
    std::vector<uint16_t> faceTag;
    std::vector<std::pair<int, int>> meshFaces; // per meshindex entry: faceoffset, numfaces
};
using SmallMeshCache = std::vector<SmallMeshResult>;

// dst must still be an unedited copy of *from
static void RemoveSmallMeshesCached(SmallMeshCache& cache, const src::Source* from, src::Source& dst,
                             float limit) {
    PULSE_PERF("lod", "RemoveSmallMeshes");
    for (const SmallMeshResult& r : cache) {
        if (r.from != from || r.limit != limit)
            continue;
        dst.face = r.face;
        dst.faceTag = r.faceTag;
        for (int mi = 0; mi < dst.nummeshes; ++mi) {
            src::SrcMesh& mesh = dst.mesh[dst.meshindex[mi]];
            mesh.faceoffset = r.meshFaces[mi].first;
            mesh.numfaces = r.meshFaces[mi].second;
        }
        return;
    }
    src::RemoveSmallMeshes(dst, limit);
    SmallMeshResult r{from, limit, dst.face, dst.faceTag, {}};
    for (int mi = 0; mi < dst.nummeshes; ++mi) {
        const src::SrcMesh& mesh = dst.mesh[dst.meshindex[mi]];
        r.meshFaces.emplace_back(mesh.faceoffset, mesh.numfaces);
    }
    cache.push_back(std::move(r));
}

// GenerateDecimatedSource: a meshoptimizer-simplified copy
// of pSrc. The vertex pool is copied verbatim and only the face lists shrink,
// so the LOD is already rigged - there is no weight transfer step. Registering
// it as a source is what gets it bone-remapped along with everything else.
static src::Source* GenerateDecimatedSource(Ctx& ctx, SmallMeshCache& smallCache, const src::Source* pSrc,
                                     float factor, const ScriptLod& lod, float smallMeshLimit) {
    pulse::perf::Timer tCopy("lod", "copy source");
    auto owned = std::make_unique<src::Source>(*pSrc);
    tCopy.Stop();
    src::Source* pDst = owned.get();
    pDst->isActiveModel = false; // LOD geometry, never a bodygroup choice itself
    ctx.in->sources.push_back(std::move(owned));

    if (smallMeshLimit > 0.0f)
        RemoveSmallMeshesCached(smallCache, pSrc, *pDst, smallMeshLimit);

    // no point simplifying geometry this LOD is about to drop
    std::vector<bool> skip(lim::kMaxSkins, false);
    { PULSE_PERF("lod", "removemesh lookup");
      for (int matID = 0; matID < lim::kMaxSkins; matID++)
          skip[matID] = IsMeshRemoved(ctx, lod, matID); }

    // static props have no skeleton to hold a seam together, so pin the border
    PULSE_PERF("lod", "SimplifyFaces");
    src::SimplifyFaces(*pDst, *pDst, factor,
                       ctx.in->archetype == Archetype::Static, &skip, -1,
                       lod.skeletalAwareDecimation);
    return pDst;
}

// A .mdlasm LOD: the full-detail source without the removed components, simplified as a whole with the node's
// settings.
static src::Source* GenerateSimplifiedSource(Ctx& ctx, const src::Source* pSrc, const ScriptLod& lod, int lodID) {
    auto owned = std::make_unique<src::Source>(*pSrc);
    src::Source* pDst = owned.get();
    pDst->isActiveModel = false;
    ctx.in->sources.push_back(std::move(owned));

    const src::MaterialTable& mats = ctx.in->mats;
    std::vector<bool> materials(pDst->mesh.size(), false);
    for (int mi = 0; mi < pDst->nummeshes; ++mi) {
        const int matID = pDst->meshindex[mi];
        if (matID < 0 || matID >= static_cast<int>(mats.materialToTexture.size()))
            continue;
        const std::string base = FileBaseName(mats.textures[mats.materialToTexture[matID]].name);
        for (const std::string& name : lod.removedMaterials)
            if (_stricmp(FileBaseName(name).c_str(), base.c_str()) == 0)
                materials[matID] = true;
    }
    std::vector<bool> parts(pDst->mergedParts.size(), false);
    for (size_t i = 0; i < parts.size(); ++i)
        parts[i] = std::find(lod.removedSources.begin(), lod.removedSources.end(), pDst->mergedParts[i]) !=
                   lod.removedSources.end();
    src::RemoveFaces(*pDst, materials, parts);

    const src::SimplifyResult r = src::SimplifyModel(*pDst, *lod.simplify);
    std::printf("LOD %d \"%s\": %d -> %d triangles, error %g\n", lodID, pSrc->filename.c_str(),
                r.trianglesBefore, r.trianglesAfter, r.error);
    if (r.droppedTriangles)
        std::fprintf(stderr,
                     "warning: LOD %d \"%s\": Simplify Across Seams joined %d triangles to a material they could "
                     "not keep; those triangles were left out\n",
                     lodID, pSrc->filename.c_str(), r.droppedTriangles);
    return pDst;
}

// GetLODSources: what geometry each LOD draws for one
// model. Priority is replacemodel, then decimatemodel, then decimateallmodel,
// and failing all three the LOD reuses the model's own full-detail source.
// A .mdlasm LOD carries only whole-model simplification settings.
static void GetLodSources(Ctx& ctx, SmallMeshCache& smallCache, Model& model) {
    const CompiledModel& m = *ctx.out;
    const int nNumLODs = static_cast<int>(m.scriptLods.size());
    model.lodSources.assign(nNumLODs, nullptr);

    for (int lodID = 0; lodID < nNumLODs; lodID++) {
        const ScriptLod& lod = m.scriptLods[lodID];
        if (lod.simplify) {
            const bool removed = std::find(lod.removedSources.begin(), lod.removedSources.end(), model.source) !=
                                 lod.removedSources.end();
            model.lodSources[lodID] = removed ? nullptr : GenerateSimplifiedSource(ctx, model.source, lod, lodID);
            continue;
        }
        src::Source* pSource = nullptr;
        bool bFound = false;
        const bool removeSmall = lod.smallMeshLimit > 0.0f &&
            (lod.smallMeshSources.empty() ||
             std::find(lod.smallMeshSources.begin(), lod.smallMeshSources.end(), model.source) !=
                 lod.smallMeshSources.end());
        bool smallRemoved = false;

        for (const LodReplacement& r : lod.modelReplacements) {
            if (r.srcSource != model.source)
                continue;
            pSource = r.source;
            bFound = true;
            break;
        }

        if (!bFound) {
            for (const LodReplacement& r : lod.generateLods) {
                if (r.srcSource != model.source)
                    continue;
                // always decimate the full-detail source, never the previous
                // LOD's - the factor means "share of the original triangles"
                pSource = GenerateDecimatedSource(
                    ctx, smallCache, model.source, r.decimation, lod,
                    removeSmall ? lod.smallMeshLimit : 0.0f);
                bFound = true;
                smallRemoved = removeSmall;
                break;
            }
        }

        if (!bFound && lod.HasDecimateAll()) {
            pSource = GenerateDecimatedSource(
                ctx, smallCache, model.source, lod.decimateAllFactor, lod,
                removeSmall ? lod.smallMeshLimit : 0.0f);
            bFound = true;
            smallRemoved = removeSmall;
        }

        if (!bFound)
            pSource = model.source;

        if (removeSmall && !smallRemoved && pSource) {
            PULSE_PERF("lod", "smallmesh-only copy");
            auto owned = std::make_unique<src::Source>(*pSource);
            RemoveSmallMeshesCached(smallCache, pSource, *owned, lod.smallMeshLimit);
            pSource = owned.get();
            pSource->isActiveModel = false;
            ctx.in->sources.push_back(std::move(owned));
        }

        model.lodSources[lodID] = pSource;
    }
}

void LoadLodSources(Ctx& ctx) {
    SmallMeshCache smallCache;
    for (Model& model : ctx.out->models) {
        if (!model.source) { // "blank" - nothing to draw at any LOD
            model.lodSources.assign(ctx.out->scriptLods.size(), nullptr);
            continue;
        }
        GetLodSources(ctx, smallCache, model);
    }
}

// ReplaceBonesRecursive: a bonetreecollapse names a bone
// and every descendant folds into it. The named bone itself is left alone.
static void ReplaceBonesRecursive(const CompiledModel& m, int globalBoneID, bool replaceThis,
                           std::vector<LodReplacement>& boneReplacements,
                           const std::string& replacementName) {
    if (replaceThis) {
        LodReplacement r;
        r.src = m.bones[globalBoneID].name;
        r.dst = replacementName;
        boneReplacements.push_back(std::move(r));
    }
    for (size_t i = 0; i < m.bones.size(); i++)
        if (m.bones[i].parent == globalBoneID)
            ReplaceBonesRecursive(m, static_cast<int>(i), true, boneReplacements,
                                  replacementName);
}

// Expand the LOD bone-collapse shorthands into ordinary replacements.
void ExpandLodBoneCollapses(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    for (ScriptLod& lod : m.scriptLods) {
        for (const LodReplacement& collapse : lod.boneTreeCollapses) {
            const int i = FindGlobalBone(m, collapse.src);
            if (i == -1)
                continue; // the bone did not survive the collapse; nothing to do
            ReplaceBonesRecursive(m, i, false, lod.boneReplacements, m.bones[i].name);
        }

        auto collapseToParent = [&](int bone) {
            if (bone < 0 || m.bones[bone].parent < 0)
                return;
            for (const LodReplacement& r : lod.boneReplacements)
                if (_stricmp(r.src.c_str(), m.bones[bone].name.c_str()) == 0)
                    return;
            lod.boneReplacements.push_back(
                {m.bones[bone].name, m.bones[m.bones[bone].parent].name});
        };

        if (lod.collapseJiggleBones)
            for (const JiggleBone& jb : m.jigglebones)
                collapseToParent(jb.bone);
        if (lod.collapseProceduralBones) {
            for (const ProceduralBone& pb : m.proceduralbones)
                collapseToParent(pb.helper);
            for (const AimAtBone& ab : m.aimatbones)
                collapseToParent(ab.bone);
        }
    }
}

// FixupReplacedBones: collapse replacement chains, so
// a->b, b->c becomes a->c, b->c.
void FixupReplacedBones(Ctx& ctx) {
    for (ScriptLod& lod : ctx.out->scriptLods) {
        bool changed;
        do {
            changed = false;
            for (size_t i = 0; i < lod.boneReplacements.size(); i++) {
                for (size_t j = 0; j < lod.boneReplacements.size(); j++) {
                    if (i == j)
                        continue;
                    if (_stricmp(lod.boneReplacements[i].src.c_str(),
                                 lod.boneReplacements[j].dst.c_str()) != 0)
                        continue;
                    // only a real change re-runs the sweep; a self-replacement
                    // would otherwise spin here forever
                    if (lod.boneReplacements[j].dst == lod.boneReplacements[i].dst)
                        continue;
                    lod.boneReplacements[j].dst = lod.boneReplacements[i].dst;
                    changed = true;
                }
            }
        } while (changed);
    }
}

// $jointcontents. Resolved against the FINAL bone table: a bone with no entry of its own takes the
// nearest ancestor that has one, and the model word when nothing in the chain matches. Naming a
// bone here keeps nothing alive - a collapsed bone only warns.
void ApplyJointContents(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    const auto& list = ctx.in->jointContents;

    // entries are unique per bone (the loader replaces rather than appends)
    auto find = [&list](const std::string& name) -> int {
        for (const auto& jc : list)
            if (_stricmp(jc.first.c_str(), name.c_str()) == 0)
                return jc.second;
        return -1;
    };

    for (size_t i = 0; i < m.bones.size(); i++) {
        m.bones[i].contents = m.contents;
        for (int j = static_cast<int>(i); j >= 0; j = m.bones[j].parent) {
            const int v = find(m.bones[j].name);
            if (v != -1) {
                m.bones[i].contents = v;
                break;
            }
        }
    }

    for (const auto& jc : list)
        if (FindGlobalBone(m, jc.first) == -1)
            std::fprintf(stderr,
                         "warning: $jointcontents names bone \"%s\", which either "
                         "doesn't exist or was optimized out\n",
                         jc.first.c_str());
}

// $jointsurfaceprop: a bone and, via the parent walk, its descendants take a
// surface property. Nearest named ancestor wins; unmatched bones stay empty so
// the writer substitutes the model default.
void ApplyJointSurfaceProps(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    const auto& list = ctx.in->jointSurfaceProps;

    auto find = [&list](const std::string& name) -> const std::string* {
        for (const auto& js : list)
            if (_stricmp(js.first.c_str(), name.c_str()) == 0)
                return &js.second;
        return nullptr;
    };

    for (size_t i = 0; i < m.bones.size(); i++)
        for (int j = static_cast<int>(i); j >= 0; j = m.bones[j].parent)
            if (const std::string* v = find(m.bones[j].name)) {
                m.bones[i].surfaceprop = *v;
                break;
            }

    for (const auto& js : list)
        if (FindGlobalBone(m, js.first) == -1)
            std::fprintf(stderr,
                         "warning: $jointsurfaceprop names bone \"%s\", which either "
                         "doesn't exist or was optimized out\n",
                         js.first.c_str());
}

// BuildBoneLODMapping: global bone -> its replacement at
// this LOD, identity where nothing replaces it. LOD 0 never has replacements,
// so its map is always the identity.
static void BuildBoneLodMapping(const CompiledModel& m, const ScriptLod& lod,
                         std::vector<int>& boneMap) {
    boneMap.resize(m.bones.size());
    for (size_t i = 0; i < boneMap.size(); i++)
        boneMap[i] = static_cast<int>(i);

    for (const LodReplacement& r : lod.boneReplacements) {
        int j = FindGlobalBone(m, r.src);
        int k = FindGlobalBone(m, r.dst);
        // a replacement naming a bone that no longer exists is not an error -
        // the collapse may legitimately have removed it
        if (j != -1 && k != -1)
            boneMap[j] = k;
    }
}

static void RemapBoneWeights(const std::vector<int>& boneMap, src::SrcBoneWeight& bw) {
    for (int i = 0; i < bw.numbones; i++)
        if (bw.bone[i] >= 0 && bw.bone[i] < static_cast<int>(boneMap.size()))
            bw.bone[i] = boneMap[bw.bone[i]];
}

// AreBoneWeightsEqual - order independent
static bool AreBoneWeightsEqual(const src::SrcBoneWeight& a, const src::SrcBoneWeight& b) {
    if (a.numbones != b.numbones)
        return false;

    // Every bone of a must appear in b with the identical weight.
    for (int i = 0; i < a.numbones; ++i) {
        const int* match = std::find(b.bone, b.bone + b.numbones, a.bone[i]);
        if (match == b.bone + b.numbones || a.weight[i] != b.weight[match - b.bone])
            return false;
    }
    return true;
}

static bool AreTangentsEqual(const LodVertex& d, const LodVertex& v) {
    return d.tangentS.x == v.tangentS.x && d.tangentS.y == v.tangentS.y &&
           d.tangentS.z == v.tangentS.z;
}

// Bit for bit except the tangent direction, which shifts when a LOD drops
// triangles. Handedness counts, so mirrored UVs never share a vertex.
static bool AreVerticesEqual(const LodVertex& d, const LodVertex& v) {
    if (d.position.x != v.position.x || d.position.y != v.position.y ||
        d.position.z != v.position.z)
        return false;
    if (!AreBoneWeightsEqual(d.boneweight, v.boneweight))
        return false;
    if (d.texcoord.x != v.texcoord.x || d.texcoord.y != v.texcoord.y)
        return false;
    if (d.normal.x != v.normal.x || d.normal.y != v.normal.y || d.normal.z != v.normal.z)
        return false;
    return d.tangentS.w == v.tangentS.w;
}

// Bucket index over one mesh's slice of the dictionary. Pure accelerator: a
// hit still runs AreVerticesEqual.
struct DictIndex {
    std::unordered_map<uint64_t, std::vector<int>> buckets;

    // -0.0f folds to +0.0f so bit-hashing agrees with float ==.
    static void Mix(uint64_t& h, float f) {
        uint32_t bits;
        f += 0.0f;
        std::memcpy(&bits, &f, sizeof(bits));
        h = (h ^ bits) * 0x100000001b3ull;
    }
    static uint64_t Hash(const LodVertex& v) {
        uint64_t h = 0xcbf29ce484222325ull;
        Mix(h, v.position.x); Mix(h, v.position.y); Mix(h, v.position.z);
        Mix(h, v.normal.x);   Mix(h, v.normal.y);   Mix(h, v.normal.z);
        Mix(h, v.texcoord.x); Mix(h, v.texcoord.y);
        Mix(h, v.tangentS.w);
        // AreBoneWeightsEqual ignores order, so the hash must too
        const src::SrcBoneWeight& bw = v.boneweight;
        std::pair<int, float> pairs[lim::kMaxSrcBoneWeights];
        const int n = bw.numbones < lim::kMaxSrcBoneWeights ? bw.numbones
                                                          : lim::kMaxSrcBoneWeights;
        for (int i = 0; i < n; ++i)
            pairs[i] = {bw.bone[i], bw.weight[i]};
        std::sort(pairs, pairs + n,
                  [](const std::pair<int, float>& a, const std::pair<int, float>& b) {
                      return a.first < b.first;
                  });
        for (int i = 0; i < n; ++i) {
            h = (h ^ static_cast<uint32_t>(pairs[i].first)) * 0x100000001b3ull;
            Mix(h, pairs[i].second);
        }
        return h;
    }

    void Build(const std::vector<LodVertex>& dict, int nStart, int nEnd) {
        buckets.clear();
        for (int i = nStart; i < nEnd; ++i)
            buckets[Hash(dict[i])].push_back(i);
    }
    void Add(const std::vector<LodVertex>& dict, int id) {
        buckets[Hash(dict[id])].push_back(id);
    }
    // An identical tangent wins, otherwise the lowest-index match: candidates
    // are inserted in ascending index order.
    int Find(const std::vector<LodVertex>& dict, const LodVertex& v) const {
        auto it = buckets.find(Hash(v));
        if (it == buckets.end())
            return -1;

        int first = -1;
        for (int id : it->second) {
            if (!AreVerticesEqual(dict[id], v))
                continue;
            if (AreTangentsEqual(dict[id], v))
                return id;
            if (first == -1)
                first = id;
        }
        return first;
    }
};

// AddVertex: the dictionary sorts every vertex it stores by bone index. LOD 0 verts are then
// re-sorted by weight in MarkRootLODBones; verts a lower LOD introduces keep the index order. That
// asymmetry is stock studiomdl's and the .vvd bytes depend on it.
static int AddDictVertex(std::vector<LodVertex>& dict, const LodVertex& v) {
    dict.push_back(v);
    SortBoneWeightByIndex(dict.back().boneweight);
    return static_cast<int>(dict.size()) - 1;
}

// FindOrCreateExactVertexInDictionary
static int FindOrCreateDictVertex(std::vector<LodVertex>& dict, const LodVertex& v,
                           src::SrcMesh* pDstMesh, DictIndex& index) {
    int id = index.Find(dict, v);
    if (id != -1) {
        dict[id].lodFlag |= v.lodFlag;
        return id - pDstMesh->vertexoffset;
    }
    id = AddDictVertex(dict, v);
    index.Add(dict, id);
    ++pDstMesh->numvertices;
    return id - pDstMesh->vertexoffset;
}

// FindMeshByMaterial: null when this LOD's source has no
// geometry for the material at all.
const src::SrcMesh* FindMeshByMaterial(const src::Source* pSrc, int nMaterialID) {
    for (int i = 0; i < pSrc->nummeshes; i++)
        if (pSrc->meshindex[i] == nMaterialID)
            return &pSrc->mesh[nMaterialID];
    return nullptr;
}

// UnifyModelLODs
static void UnifyModelLods(Ctx& ctx, Model& model) {
    CompiledModel& m = *ctx.out;
    const int nNumLODs = static_cast<int>(model.lodSources.size());

    model.meshVertIndexMaps.assign(nNumLODs, {});
    for (int lodID = 0; lodID < nNumLODs; lodID++)
        if (model.lodSources[lodID])
            model.meshVertIndexMaps[lodID].assign(
                model.lodSources[lodID]->globalVertices.size(), 0);

    model.meshes.assign(lim::kMaxSkins, src::SrcMesh{});

    // the mesh loop is driven by the model's own source, so the mesh slots line
    // up with what the .mdl writer emits regardless of what a LOD replaced
    for (int nMeshID = 0; nMeshID < model.source->nummeshes; nMeshID++) {
        src::SrcMesh* pVertexDictMesh = &model.meshes[model.source->meshindex[nMeshID]];
        pVertexDictMesh->numvertices = 0;
        pVertexDictMesh->vertexoffset = static_cast<int>(model.vertices.size());
        pVertexDictMesh->numfaces = 0;
        pVertexDictMesh->faceoffset = static_cast<int>(model.faces.size());

        const src::Source* pLod0 = model.lodSources[0];
        if (!pLod0)
            continue;

        const int nMaterialID = pLod0->meshindex[nMeshID];
        const src::MaterialTable& mats = ctx.in->mats;
        if (nMaterialID >= 0 && nMaterialID < static_cast<int>(mats.materialToTexture.size()))
            std::printf("Processing LOD for material: %s\n",
                mats.textures[mats.materialToTexture[nMaterialID]].name.c_str());
        const src::SrcMesh* pLod0Mesh = FindMeshByMaterial(pLod0, nMaterialID);
        if (!pLod0Mesh)
            continue;

        // CopyVerts: the whole root LOD, in source order
        pulse::perf::Timer tRoot("unify lods", "root lod verts");
        const int nStart = static_cast<int>(model.vertices.size());
        for (int v = 0; v < pLod0Mesh->numvertices; v++) {
            const int nSrcID = pLod0Mesh->vertexoffset + v;
            const src::SrcVertex& sv = pLod0->globalVertices[nSrcID];
            LodVertex lv;
            lv.boneweight = sv.boneweight;
            lv.position = sv.position;
            lv.normal = sv.normal;
            lv.texcoord = sv.texcoord;
            lv.tangentS = sv.tangentS;
            lv.lodFlag = 1 << 0;
            const int id = AddDictVertex(model.vertices, lv);
            model.meshVertIndexMaps[0][nSrcID] = id - pVertexDictMesh->vertexoffset;
        }
        pVertexDictMesh->numvertices = pLod0Mesh->numvertices;

        // MarkRootLODBones: collapse + weight-sort + bone LOD flags
        {
            std::vector<int> boneMap;
            BuildBoneLodMapping(m, m.scriptLods[0], boneMap);
            for (int v = nStart; v < static_cast<int>(model.vertices.size()); v++) {
                src::SrcBoneWeight& bw = model.vertices[v].boneweight;
                RemapBoneWeights(boneMap, bw);
                CollapseBoneWeights(bw);
                SortBoneWeightByWeight(bw);
                for (int j = 0; j < bw.numbones; ++j)
                    m.bones[bw.bone[j]].flags |= BONE_USED_BY_VERTEX_LOD0;
            }
        }

        // CopyFaces: only the root LOD's faces are stored; every lower LOD's
        // faces are rebuilt from its own source through meshVertIndexMaps
        for (int f = 0; f < pLod0Mesh->numfaces; f++) {
            model.faces.push_back(pLod0->face[pLod0Mesh->faceoffset + f]);
            pVertexDictMesh->numfaces++;
        }

        // Lower LODs reuse root-LOD vertices wherever they match exactly, and
        // append to the shared pool where they do not. Built after
        // MarkRootLODBones, which rewrites the LOD0 bone weights in place.
        // hashing the root LOD is only worth it if something looks it up
        bool anyLowerLod = false;
        for (int lodID = 1; lodID < nNumLODs && !anyLowerLod; ++lodID)
            anyLowerLod = model.lodSources[lodID] != nullptr;

        tRoot.Stop();
        DictIndex dictIndex;
        if (anyLowerLod) {
            PULSE_PERF("unify lods", "dict index build");
            dictIndex.Build(model.vertices, pVertexDictMesh->vertexoffset,
                            pVertexDictMesh->vertexoffset + pVertexDictMesh->numvertices);
        }

        PULSE_PERF("unify lods", "lower lod match");
        for (int lodID = 1; lodID < nNumLODs; ++lodID) {
            const src::Source* pCurrLod = model.lodSources[lodID];
            if (!pCurrLod)
                continue;
            // the material may be absent from this LOD, or removemesh'd away
            if (IsMeshRemoved(ctx, m.scriptLods[lodID], nMaterialID))
                continue;
            const src::SrcMesh* pCurrMesh = FindMeshByMaterial(pCurrLod, nMaterialID);
            if (!pCurrMesh)
                continue;

            std::vector<int> boneMap;
            BuildBoneLodMapping(m, m.scriptLods[lodID], boneMap);

            for (int v = 0; v < pCurrMesh->numvertices; ++v) {
                const int nSrcID = pCurrMesh->vertexoffset + v;
                const src::SrcVertex& sv = pCurrLod->globalVertices[nSrcID];

                LodVertex lv;
                lv.boneweight = sv.boneweight;
                lv.position = sv.position;
                lv.normal = sv.normal;
                lv.texcoord = sv.texcoord;
                lv.tangentS = sv.tangentS;
                lv.lodFlag = 1 << lodID;

                RemapBoneWeights(boneMap, lv.boneweight);
                CollapseBoneWeights(lv.boneweight);
                SortBoneWeightByWeight(lv.boneweight);

                for (int j = 0; j < lv.boneweight.numbones; ++j)
                    m.bones[lv.boneweight.bone[j]].flags |= (BONE_USED_BY_VERTEX_LOD0 << lodID);

                model.meshVertIndexMaps[lodID][nSrcID] =
                    FindOrCreateDictVertex(model.vertices, lv, pVertexDictMesh, dictIndex);
            }
        }
    }
}

void UnifyLods(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    // Clear pre-promotion root LOD bits so dropped bones do not stay tagged at LOD 0.
    if (ctx.in->minLod > 0) {
        for (Bone& b : m.bones)
            b.flags &= ~BONE_USED_BY_VERTEX_LOD0;
    }

    for (Model& model : m.models) {
        if (_stricmp(model.name.c_str(), "blank") == 0)
            continue;
        if (!model.source)
            continue;
        UnifyModelLods(ctx, model);
    }

    // MarkParentBoneLODs
    for (size_t i = 0; i < m.bones.size(); i++) {
        int flags = m.bones[i].flags & BONE_USED_BY_VERTEX_MASK;
        int p = m.bones[i].parent;
        while (p != -1) {
            m.bones[p].flags |= flags;
            p = m.bones[p].parent;
        }
    }

    // Propagate usage flags from procedural helpers to their driver/aim dependencies.
    auto propagateUp = [&](int bone, int flags) -> bool {
        bool changed = false;
        for (int p = bone; p != -1; p = m.bones[p].parent) {
            if ((m.bones[p].flags & flags) != flags) {
                m.bones[p].flags |= flags;
                changed = true;
            }
        }
        return changed;
    };

    bool changed = true;
    while (changed) {
        changed = false;
        for (const ProceduralBone& pb : m.proceduralbones) {
            if (pb.helper < 0 || pb.driver < 0)
                continue;
            const int flags = m.bones[pb.helper].flags & BONE_USED_BY_ANYTHING;
            if (flags)
                changed |= propagateUp(pb.driver, flags);
        }
        for (const AimAtBone& ab : m.aimatbones) {
            if (ab.bone < 0)
                continue;
            const int flags = m.bones[ab.bone].flags & BONE_USED_BY_ANYTHING;
            if (!flags)
                continue;
            if (ab.parent >= 0)
                changed |= propagateUp(ab.parent, flags);
            if (ab.aimBone >= 0)
                changed |= propagateUp(ab.aimBone, flags);
            if (ab.aimAttach >= 0 && ab.aimAttach < static_cast<int>(m.attachments.size())) {
                const int attBone = m.attachments[ab.aimAttach].bone;
                if (attBone >= 0)
                    changed |= propagateUp(attBone, flags);
            }
        }
    }
}

} // namespace pulse::compile::detail
