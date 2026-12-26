// writevvd.cpp - the .vvd, and the fixup pass that sorts vertexes by LOD across the .mdl, .vvd and .vtx
// (FixupToSortedLODVertexes).

#include "write/mdlbuffer.h"

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <vector>

#include "format/vtx.h"
#include "format/vvd.h"
#include "perf.h"
#include "pulselimits.h"

namespace pulse::writer::detail {

// 48 bytes of vertex + 16 of tangent each, plus header, fixup table, and
// alignment slack: each block costs one ALIGN16 in the vertex pass and one
// more in the tangent pass, so budget 32 per block and a little over.
static size_t VvdBufferSize(size_t numVerts, size_t numBlocks, size_t numFixups) {
    return sizeof(fmt::vertexFileHeader_t) + numFixups * sizeof(fmt::vertexFileFixup_t) +
           numVerts * (sizeof(fmt::mstudiovertex_t) + 4 * sizeof(float)) + (numBlocks + 4) * 32;
}

// ---------------------------------------------------------------------------
// WriteVertices: first-pass .vvd buffer
// ---------------------------------------------------------------------------
std::vector<uint8_t> BuildVvd(cm::CompiledModel& m, int32_t checksum) {
    size_t totalVerts = 0;
    for (const cm::Model& model : m.models)
        totalVerts += model.vertices.size();
    Buf buf(VvdBufferSize(totalVerts, m.models.size(), 0));

    fmt::vertexFileHeader_t* fileHeader = buf.Reserve<fmt::vertexFileHeader_t>();
    fileHeader->id = fmt::kIdVertexFile;
    fileHeader->version = fmt::kVertexFileVersion;
    fileHeader->checksum = checksum;
    fileHeader->numFixups = 0;
    fileHeader->fixupTableStart = 0;
    fileHeader->numLODs = 1;
    fileHeader->numLODVertexes[0] = 0;

    g_vvdReport.clear();
    size_t vcur = buf.pos;

    buf.Align16();
    fileHeader->vertexDataStart = static_cast<int32_t>(buf.pos);
    for (cm::Model& model : m.models) {
        if (model.vertices.empty())
            continue;
        buf.Align16();
        fmt::mstudiovertex_t* pVert = reinterpret_cast<fmt::mstudiovertex_t*>(buf.p());
        buf.pos += model.vertices.size() * sizeof(fmt::mstudiovertex_t);
        for (size_t j = 0; j < model.vertices.size(); j++) {
            const cm::LodVertex& v = model.vertices[j];
            CopyV3(pVert[j].m_vecPosition, v.position);
            CopyV3(pVert[j].m_vecNormal, v.normal);
            pVert[j].m_vecTexCoord = {v.texcoord.x, v.texcoord.y};
            memset(&pVert[j].m_BoneWeights, 0, sizeof(fmt::mstudioboneweight_t));
            pVert[j].m_BoneWeights.numbones = static_cast<uint8_t>(v.boneweight.numbones);
            for (int k = 0; k < v.boneweight.numbones; k++) {
                pVert[j].m_BoneWeights.bone[k] = static_cast<uint8_t>(v.boneweight.bone[k]);
                pVert[j].m_BoneWeights.weight[k] = v.boneweight.weight[k];
            }
        }
        fileHeader->numLODVertexes[0] += static_cast<int32_t>(model.vertices.size());
        Report(g_vvdReport, "vertices   %7zu bytes (%d vertices)", buf.pos - vcur,
               static_cast<int>(model.vertices.size()));
        vcur = buf.pos;
    }

    buf.Align4();
    fileHeader->tangentDataStart = static_cast<int32_t>(buf.pos);
    for (cm::Model& model : m.models) {
        if (model.vertices.empty())
            continue;
        buf.Align4();
        float* pt = reinterpret_cast<float*>(buf.p());
        buf.pos += model.vertices.size() * 4 * sizeof(float);
        for (size_t j = 0; j < model.vertices.size(); j++) {
            pt[j * 4 + 0] = model.vertices[j].tangentS.x;
            pt[j * 4 + 1] = model.vertices[j].tangentS.y;
            pt[j * 4 + 2] = model.vertices[j].tangentS.z;
            pt[j * 4 + 3] = model.vertices[j].tangentS.w;
        }
        Report(g_vvdReport, "tangents   %7zu bytes (%d vertices)", buf.pos - vcur,
               static_cast<int>(model.vertices.size()));
        vcur = buf.pos;
    }
    Report(g_vvdReport, "total      %7zu bytes", buf.cur);

    return std::vector<uint8_t>(buf.start(), buf.start() + buf.cur);
}

// ---------------------------------------------------------------------------
// FixupToSortedLODVertexes in-memory
// ---------------------------------------------------------------------------
struct UsedVertex {
    int meshVertID;
    int finalMeshVertID;
    int vertexOffset;
    int lodFlags;
};

struct LodMeshInfo {
    int offsets[lim::kMaxNumLods] = {};
    int numVertexes[lim::kMaxNumLods] = {};
};

struct VertexPool {
    std::vector<UsedVertex> vertexList;
    std::vector<int> vertexMap;
    int numVertexes = 0;
    LodMeshInfo lodMeshInfo;
};

static int Log2i(int v) {
    int r = 0;
    while (v > 1) {
        v >>= 1;
        r++;
    }
    return r;
}

static int CompareUsedVertexes(const void* a, const void* b) {
    const UsedVertex* va = static_cast<const UsedVertex*>(a);
    const UsedVertex* vb = static_cast<const UsedVertex*>(b);
    int lodA = Log2i(va->lodFlags);
    int lodB = Log2i(vb->lodFlags);
    int sort = lodB - lodA;
    if (sort) return sort;
    sort = va->vertexOffset - vb->vertexOffset;
    if (sort) return sort;
    return va->meshVertID - vb->meshVertID;
}

static void FindVertexOffsets(int vertexOffset, int* offsets, int* counts, int numLODs,
                       const std::vector<UsedVertex>& list) {
    // find the runs of the target mesh (identified by vertexOffset) per lod
    for (int n = 0; n < numLODs; n++) {
        offsets[n] = 0;
        counts[n] = 0;
    }
    for (int i = 0; i < static_cast<int>(list.size()); i++) {
        if (list[i].vertexOffset != vertexOffset)
            continue;
        int lod = Log2i(list[i].lodFlags);
        if (!counts[lod])
            offsets[lod] = i;
        counts[lod]++;
    }
}

// vtx buffer accessors (legacy layout aware)
struct VtxNav {
    uint8_t* base;
    bool legacy;
    fmt::vtx::FileHeader_t* hdr() { return reinterpret_cast<fmt::vtx::FileHeader_t*>(base); }
    fmt::vtx::BodyPartHeader_t* bodyPart(int i) {
        return reinterpret_cast<fmt::vtx::BodyPartHeader_t*>(base + hdr()->bodyPartOffset) + i;
    }
    fmt::vtx::ModelHeader_t* model(fmt::vtx::BodyPartHeader_t* bp, int i) {
        return reinterpret_cast<fmt::vtx::ModelHeader_t*>(
                   reinterpret_cast<uint8_t*>(bp) + bp->modelOffset) + i;
    }
    fmt::vtx::ModelLODHeader_t* lod(fmt::vtx::ModelHeader_t* mh, int i) {
        return reinterpret_cast<fmt::vtx::ModelLODHeader_t*>(
                   reinterpret_cast<uint8_t*>(mh) + mh->lodOffset) + i;
    }
    fmt::vtx::MeshHeader_t* mesh(fmt::vtx::ModelLODHeader_t* lh, int i) {
        return reinterpret_cast<fmt::vtx::MeshHeader_t*>(
                   reinterpret_cast<uint8_t*>(lh) + lh->meshOffset) + i;
    }
    // stride-aware strip group; returns pointers to the shared leading fields
    uint8_t* stripGroupRaw(fmt::vtx::MeshHeader_t* mh, int i) {
        size_t stride = legacy ? sizeof(fmt::vtx::LegacyStripGroupHeader_t)
                               : sizeof(fmt::vtx::StripGroupHeader_t);
        return reinterpret_cast<uint8_t*>(mh) + mh->stripGroupHeaderOffset + i * stride;
    }
};

// shared leading fields of both strip group layouts
struct SGCommon {
    int32_t numVerts;
    int32_t vertOffset;
    int32_t numIndices;
    int32_t indexOffset;
    int32_t numStrips;
    int32_t stripOffset;
};

bool FixupBuffers(cm::CompiledModel& m, std::vector<uint8_t>& mdlBuf,
                  std::vector<uint8_t>& vvdBuf, std::vector<uint8_t>& vtxBuf, bool legacyVtx,
                  std::string* err, std::vector<uint8_t>* vtxBuf2) {
    fmt::studiohdr_t* pStudioHdr = reinterpret_cast<fmt::studiohdr_t*>(mdlBuf.data());
    VtxNav vtx{vtxBuf.data(), legacyVtx};
    int numLODs = vtx.hdr()->numLODs;

    // ---- BuildSortedVertexList ----
    pulse::perf::Timer tSort("fixup", "BuildSortedVertexList");
    std::vector<VertexPool> pools;
    {
        auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
            mdlBuf.data() + pStudioHdr->bodypartindex);
        for (int i = 0; i < pStudioHdr->numbodyparts; i++) {
            fmt::mstudiobodyparts_t* bp = &bodyparts[i];
            auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
            for (int j = 0; j < bp->nummodels; j++)
                pools.resize(pools.size() + models[j].nummeshes);
        }
    }

    int numVertexPools = 0;
    {
        auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
            mdlBuf.data() + pStudioHdr->bodypartindex);
        for (int i = 0; i < vtx.hdr()->numBodyParts; i++) {
            fmt::vtx::BodyPartHeader_t* vbp = vtx.bodyPart(i);
            fmt::mstudiobodyparts_t* bp = &bodyparts[i];
            auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
            for (int j = 0; j < vbp->numModels; j++) {
                fmt::vtx::ModelHeader_t* vmh = vtx.model(vbp, j);
                fmt::mstudiomodel_t* sm = &models[j];

                int poolStart = numVertexPools;
                int vertexOffset = 0;
                for (int mm = 0; mm < poolStart; mm++)
                    vertexOffset += pools[mm].numVertexes;
                auto* meshes = reinterpret_cast<fmt::mstudiomesh_t*>(
                    reinterpret_cast<uint8_t*>(sm) + sm->meshindex);
                for (int k = 0; k < sm->nummeshes; k++) {
                    int numMeshVertexes = meshes[k].numvertices;
                    VertexPool& pool = pools[numVertexPools];
                    pool.numVertexes = numMeshVertexes;
                    pool.vertexList.resize(numMeshVertexes);
                    pool.vertexMap.resize(numMeshVertexes);
                    for (int n = 0; n < numMeshVertexes; n++) {
                        pool.vertexList[n] = {n, -1, vertexOffset, 0};
                        pool.vertexMap[n] = n;
                    }
                    numVertexPools++;
                    vertexOffset += numMeshVertexes;
                }

                for (int currLod = 0; currLod < numLODs; currLod++) {
                    fmt::vtx::ModelLODHeader_t* vlh = vtx.lod(vmh, currLod);
                    if (vlh->numMeshes != sm->nummeshes) {
                        if (err) *err = "vtx/mdl mesh count mismatch";
                        return false;
                    }
                    for (int k = 0; k < vlh->numMeshes; k++) {
                        fmt::vtx::MeshHeader_t* vmesh = vtx.mesh(vlh, k);
                        for (int mm = 0; mm < vmesh->numStripGroups; mm++) {
                            uint8_t* sgRaw = vtx.stripGroupRaw(vmesh, mm);
                            SGCommon* sg = reinterpret_cast<SGCommon*>(sgRaw);
                            VertexPool& pool = pools[poolStart + k];
                            for (int n = 0; n < sg->numVerts; n++) {
                                auto* v = reinterpret_cast<fmt::vtx::Vertex_t*>(
                                    sgRaw + sg->vertOffset) + n;
                                if (v->origMeshVertID >= pool.numVertexes) {
                                    if (err) *err = "vtx vertex out of range";
                                    return false;
                                }
                                pool.vertexList[v->origMeshVertID].lodFlags |= 1 << currLod;
                            }
                        }
                    }
                }
            }
        }
    }

    // flatten
    std::vector<UsedVertex> vertexList;
    for (VertexPool& pool : pools) {
        for (UsedVertex& v : pool.vertexList)
            if (!v.lodFlags)
                v.lodFlags = 1 << (numLODs - 1);
        vertexList.insert(vertexList.end(), pool.vertexList.begin(), pool.vertexList.end());
    }
    int numVertexes = static_cast<int>(vertexList.size());

    if (numVertexes > 0)
        qsort(vertexList.data(), numVertexes, sizeof(UsedVertex), CompareUsedVertexes);

    // map (vertexOffset, meshVertID) -> sorted index. Indexed rather than scanned: stock studiomdl
    // scans vertexList for every vertex, which is O(numVertexes^2) and dominated write time on
    // character models. Building the index k-ascending and keeping the first entry per key
    // reproduces the scan's first-match-wins result exactly.
    {
        std::unordered_map<uint64_t, int> sortedIndex;
        sortedIndex.reserve(static_cast<size_t>(numVertexes) * 2);
        for (int k = 0; k < numVertexes; k++) {
            uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(vertexList[k].vertexOffset))
                            << 32) |
                           static_cast<uint32_t>(vertexList[k].meshVertID);
            sortedIndex.emplace(key, k); // first k wins
        }

        int vertexOffset = 0;
        for (VertexPool& pool : pools) {
            for (int j = 0; j < pool.numVertexes; j++) {
                uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(vertexOffset)) << 32) |
                               static_cast<uint32_t>(j);
                auto it = sortedIndex.find(key);
                if (it != sortedIndex.end())
                    pool.vertexMap[j] = it->second;
            }
            vertexOffset += pool.numVertexes;
        }
    }

    // per-mesh lod runs + final vertex ids
    {
        auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
            mdlBuf.data() + pStudioHdr->bodypartindex);
        int finalMeshVertID = 0;
        int poolStart = 0;
        for (int i = 0; i < pStudioHdr->numbodyparts; i++) {
            fmt::mstudiobodyparts_t* bp = &bodyparts[i];
            auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
            for (int j = 0; j < bp->nummodels; j++) {
                fmt::mstudiomodel_t* sm = &models[j];
                int vertexOffset = 0;
                for (int n = 0; n < poolStart; n++)
                    vertexOffset += pools[n].numVertexes;
                auto* meshes = reinterpret_cast<fmt::mstudiomesh_t*>(
                    reinterpret_cast<uint8_t*>(sm) + sm->meshindex);
                for (int mm = 0; mm < sm->nummeshes; mm++) {
                    int offsets[lim::kMaxNumLods] = {};
                    int counts[lim::kMaxNumLods] = {};
                    if (meshes[mm].numvertices != 0)
                        FindVertexOffsets(vertexOffset, offsets, counts, numLODs, vertexList);
                    for (int n = 0; n < numLODs; n++) {
                        if (!counts[n]) offsets[n] = 0;
                        pools[poolStart + mm].lodMeshInfo.offsets[n] = offsets[n];
                        pools[poolStart + mm].lodMeshInfo.numVertexes[n] = counts[n];
                    }
                    int baseMeshVertID = finalMeshVertID;
                    for (int n = numLODs - 1; n >= 0; n--) {
                        for (int p = 0; p < counts[n]; p++) {
                            vertexList[offsets[n] + p].finalMeshVertID =
                                finalMeshVertID - baseMeshVertID;
                            finalMeshVertID++;
                        }
                    }
                    vertexOffset += pools[poolStart + mm].numVertexes;
                }
                poolStart += sm->nummeshes;
            }
        }
    }

    tSort.Stop();
    // ---- FixupVVDFile: rebuild the vvd ----
    pulse::perf::Timer tVvd("fixup", "FixupVVDFile");
    {
        fmt::vertexFileHeader_t* oldHdr =
            reinterpret_cast<fmt::vertexFileHeader_t*>(vvdBuf.data());

        // count fixups; single mesh / single lod forces zero
        int numFixups = 0;
        int numMeshes = 0;
        {
            auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
                mdlBuf.data() + pStudioHdr->bodypartindex);
            for (int i = 0; i < pStudioHdr->numbodyparts; i++) {
                fmt::mstudiobodyparts_t* bp = &bodyparts[i];
                auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                    reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
                for (int j = 0; j < bp->nummodels; j++) {
                    fmt::mstudiomodel_t* sm = &models[j];
                    auto* meshes = reinterpret_cast<fmt::mstudiomesh_t*>(
                        reinterpret_cast<uint8_t*>(sm) + sm->meshindex);
                    int k = 0;
                    for (k = 0; k < sm->nummeshes; k++) {
                        if (!meshes[k].numvertices)
                            continue;
                        for (int n = numLODs - 1; n >= 0; n--)
                            if (pools[numMeshes + k].lodMeshInfo.numVertexes[n])
                                numFixups++;
                    }
                    numMeshes += k;
                }
            }
        }
        if (numMeshes == 1 || numFixups == 1 || numLODs == 1)
            numFixups = 0;

        Buf nb(VvdBufferSize(static_cast<size_t>(numVertexes), 2,
                             static_cast<size_t>(numFixups)));
        fmt::vertexFileHeader_t* newHdr = nb.Reserve<fmt::vertexFileHeader_t>();
        *newHdr = *oldHdr;
        newHdr->numLODs = numLODs;
        newHdr->numFixups = numFixups;

        nb.Align4();
        fmt::vertexFileFixup_t* fixupTable =
            reinterpret_cast<fmt::vertexFileFixup_t*>(nb.p());
        newHdr->fixupTableStart = static_cast<int32_t>(nb.pos);
        nb.pos += numFixups * sizeof(fmt::vertexFileFixup_t);

        nb.Align16();
        fmt::mstudiovertex_t* newVerts = reinterpret_cast<fmt::mstudiovertex_t*>(nb.p());
        newHdr->vertexDataStart = static_cast<int32_t>(nb.pos);
        nb.pos += numVertexes * sizeof(fmt::mstudiovertex_t);

        nb.Align16();
        float* newTangents = reinterpret_cast<float*>(nb.p());
        newHdr->tangentDataStart = static_cast<int32_t>(nb.pos);
        nb.pos += numVertexes * 4 * sizeof(float);

        uint8_t* oldVertexBase = vvdBuf.data() + oldHdr->vertexDataStart;
        uint8_t* oldTangentBase = vvdBuf.data() + oldHdr->tangentDataStart;

        // aggregate lod vert counts
        int maxCount = -1;
        for (int n = numLODs - 1; n >= 0; n--) {
            int mask = 1 << n;
            for (int p = 0; p < numVertexes; p++)
                if (mask & vertexList[p].lodFlags)
                    if (maxCount < p) maxCount = p;
            newHdr->numLODVertexes[n] = maxCount + 1;
        }
        for (int n = numLODs; n < lim::kMaxNumLods; n++)
            newHdr->numLODVertexes[n] = newHdr->numLODVertexes[numLODs - 1];

        if (numFixups) {
            int numOutFixups = 0;
            auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
                mdlBuf.data() + pStudioHdr->bodypartindex);
            numMeshes = 0;
            for (int i = 0; i < pStudioHdr->numbodyparts; i++) {
                fmt::mstudiobodyparts_t* bp = &bodyparts[i];
                auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                    reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
                for (int j = 0; j < bp->nummodels; j++) {
                    fmt::mstudiomodel_t* sm = &models[j];
                    auto* meshes = reinterpret_cast<fmt::mstudiomesh_t*>(
                        reinterpret_cast<uint8_t*>(sm) + sm->meshindex);
                    for (int k = 0; k < sm->nummeshes; k++) {
                        if (!meshes[k].numvertices)
                            continue;
                        for (int n = numLODs - 1; n >= 0; n--) {
                            LodMeshInfo& info = pools[numMeshes + k].lodMeshInfo;
                            if (!info.numVertexes[n])
                                continue;
                            fixupTable[numOutFixups].lod = n;
                            fixupTable[numOutFixups].numVertexes = info.numVertexes[n];
                            fixupTable[numOutFixups].sourceVertexID = info.offsets[n];
                            numOutFixups++;
                        }
                    }
                    numMeshes += sm->nummeshes;
                }
            }
        }

        // flat lookup of old verts
        std::vector<const fmt::mstudiovertex_t*> flatVerts;
        std::vector<const float*> flatTangents;
        {
            auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
                mdlBuf.data() + pStudioHdr->bodypartindex);
            for (int i = 0; i < pStudioHdr->numbodyparts; i++) {
                fmt::mstudiobodyparts_t* bp = &bodyparts[i];
                auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                    reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
                for (int j = 0; j < bp->nummodels; j++) {
                    fmt::mstudiomodel_t* sm = &models[j];
                    const fmt::mstudiovertex_t* oldV =
                        reinterpret_cast<const fmt::mstudiovertex_t*>(
                            oldVertexBase + sm->vertexindex);
                    const float* oldT = reinterpret_cast<const float*>(
                        oldTangentBase + sm->tangentsindex);
                    auto* meshes = reinterpret_cast<fmt::mstudiomesh_t*>(
                        reinterpret_cast<uint8_t*>(sm) + sm->meshindex);
                    for (int k = 0; k < sm->nummeshes; k++) {
                        for (int n = 0; n < meshes[k].numvertices; n++) {
                            flatVerts.push_back(&oldV[meshes[k].vertexoffset + n]);
                            flatTangents.push_back(&oldT[(meshes[k].vertexoffset + n) * 4]);
                        }
                    }
                }
            }
        }

        for (int i = 0; i < numVertexes; i++) {
            int oldIndex = vertexList[i].vertexOffset + vertexList[i].meshVertID;
            memcpy(&newVerts[i], flatVerts[oldIndex], sizeof(fmt::mstudiovertex_t));
            memcpy(&newTangents[i * 4], flatTangents[oldIndex], 4 * sizeof(float));
        }

        vvdBuf.assign(nb.start(), nb.start() + nb.cur);
    }

    tVvd.Stop();
    // ---- FixupVTXFile: remap origMeshVertIDs ----
    pulse::perf::Timer tVtx("fixup", "FixupVTXFile");
    // Buffer-local: reads the vvd sort (pools/vertexList) computed above and
    // touches only the vtx buffer, so dx90 and dx80 both remap off one sort.
    auto remapVtx = [&](VtxNav& nav) {
        int poolStart = 0;
        auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
            mdlBuf.data() + pStudioHdr->bodypartindex);
        for (int i = 0; i < nav.hdr()->numBodyParts; i++) {
            fmt::vtx::BodyPartHeader_t* vbp = nav.bodyPart(i);
            fmt::mstudiobodyparts_t* bp = &bodyparts[i];
            auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
            for (int j = 0; j < vbp->numModels; j++) {
                fmt::vtx::ModelHeader_t* vmh = nav.model(vbp, j);
                fmt::mstudiomodel_t* sm = &models[j];
                for (int currLod = 0; currLod < numLODs; currLod++) {
                    fmt::vtx::ModelLODHeader_t* vlh = nav.lod(vmh, currLod);
                    for (int k = 0; k < vlh->numMeshes; k++) {
                        fmt::vtx::MeshHeader_t* vmesh = nav.mesh(vlh, k);
                        for (int mm = 0; mm < vmesh->numStripGroups; mm++) {
                            uint8_t* sgRaw = nav.stripGroupRaw(vmesh, mm);
                            SGCommon* sg = reinterpret_cast<SGCommon*>(sgRaw);
                            for (int n = 0; n < sg->numVerts; n++) {
                                auto* v = reinterpret_cast<fmt::vtx::Vertex_t*>(
                                    sgRaw + sg->vertOffset) + n;
                                int newID = pools[poolStart + k].vertexMap[v->origMeshVertID];
                                newID = vertexList[newID].finalMeshVertID;
                                v->origMeshVertID = static_cast<uint16_t>(newID);
                            }
                        }
                    }
                }
                poolStart += sm->nummeshes;
            }
        }
    };
    remapVtx(vtx);
    if (vtxBuf2) {
        VtxNav vtx2{vtxBuf2->data(), legacyVtx};
        remapVtx(vtx2);
    }

    tVtx.Stop();
    // ---- FixupMDLFile: numLODVertexes + null material ptrs ----
    PULSE_PERF("fixup", "FixupMDLFile");
    {
        auto* bodyparts = reinterpret_cast<fmt::mstudiobodyparts_t*>(
            mdlBuf.data() + pStudioHdr->bodypartindex);
        int numMeshes = 0;
        for (int i = 0; i < pStudioHdr->numbodyparts; i++) {
            fmt::mstudiobodyparts_t* bp = &bodyparts[i];
            auto* models = reinterpret_cast<fmt::mstudiomodel_t*>(
                reinterpret_cast<uint8_t*>(bp) + bp->modelindex);
            for (int j = 0; j < bp->nummodels; j++) {
                fmt::mstudiomodel_t* sm = &models[j];
                auto* meshes = reinterpret_cast<fmt::mstudiomesh_t*>(
                    reinterpret_cast<uint8_t*>(sm) + sm->meshindex);
                for (int mm = 0; mm < sm->nummeshes; mm++) {
                    LodMeshInfo& info = pools[numMeshes + mm].lodMeshInfo;
                    int n = 0;
                    for (n = 0; n < numLODs; n++) {
                        int total = 0;
                        for (int p = n; p < numLODs; p++)
                            total += info.numVertexes[p];
                        meshes[mm].vertexdata.numLODVertexes[n] = total;
                    }
                    for (int p = n; p < lim::kMaxNumLods; p++)
                        meshes[mm].vertexdata.numLODVertexes[p] =
                            meshes[mm].vertexdata.numLODVertexes[numLODs - 1];

                    // fix the flexes: vanim indices remap
                    // from mesh-relative to the final fixed vertex order
                    for (int fx = 0; fx < meshes[mm].numflexes; fx++) {
                        auto* pFlex = reinterpret_cast<fmt::mstudioflex_t*>(
                            reinterpret_cast<uint8_t*>(&meshes[mm]) + meshes[mm].flexindex) + fx;
                        uint8_t* pvanim =
                            reinterpret_cast<uint8_t*>(pFlex) + pFlex->vertindex;
                        size_t nVAnimSizeBytes =
                            (pFlex->vertanimtype == fmt::STUDIO_VERT_ANIM_WRINKLE)
                                ? sizeof(fmt::mstudiovertanim_wrinkle_t)
                                : sizeof(fmt::mstudiovertanim_t);
                        for (int p = 0; p < pFlex->numverts; p++, pvanim += nVAnimSizeBytes) {
                            auto* pVA = reinterpret_cast<fmt::mstudiovertanim_t*>(pvanim);
                            if (pVA->index >= meshes[mm].numvertices)
                                return false;
                            int newMeshVertID =
                                pools[numMeshes + mm].vertexMap[pVA->index];
                            newMeshVertID = vertexList[newMeshVertID].finalMeshVertID;
                            pVA->index = static_cast<uint16_t>(newMeshVertID);
                        }
                    }
                }
                numMeshes += sm->nummeshes;
            }
        }
        // material pointer slots are already zero in our buffer
    }

    return true;
}

} // namespace pulse::writer::detail
