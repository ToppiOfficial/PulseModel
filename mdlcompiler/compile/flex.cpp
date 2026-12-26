// flex.cpp - vertex animation and flex culling.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "perf.h"

namespace pulse::compile::detail {

// ---------------------------------------------------------------------------
// RemapVertexAnimationsNewVersion: map every flexkey's source-space morph deltas onto the model's
// final vertex pool. stock studiomdl nearest-neighbor search uses a CUtlSphereTree, but its leaf
// test is an exact float `distSq <= radius*radius` (an exact sphere-vs-sphere test with point
// leaves), so a brute-force scan with the same float math yields the IDENTICAL candidate set;
// candidate order doesn't matter (the update is a per-index scatter). The shrinking searchRadius
// couples consecutive j iterations - preserved exactly.
// ---------------------------------------------------------------------------
constexpr float kMaxVAnimDist = 0.3873f; // MAX_VANIM_DIST
constexpr uint8_t kVertAnimNormal = 0;   // STUDIO_VERT_ANIM_NORMAL
constexpr uint8_t kVertAnimWrinkle = 1;  // STUDIO_VERT_ANIM_WRINKLE

// `split` masks a delta to one side of the midline: base vertex X - stock studiomdl's axis, not a
// choice - smoothstepped across the 2*|split| band, sign picking the side.
//
// A paired key spends it as balance at full scale instead. One clamped t: stock studiomdl's two
// branches are the same formula with flipped bounds.
static void ComputeSideAndScale(const FlexKey& key, float baseX, float* side, float* scale) {
    float t = (key.split - baseX) / (2.0f * key.split);
    t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    *scale = 3.0f * t * t - 2.0f * t * t * t;
    *side = 0.0f;
    if (key.flexpair != 0) {
        *side = 1.0f - *scale;
        *scale = 1.0f;
    }
}

src::SrcMorphAnim* FindSourceMorph(src::Source* pSource, const char* name) {
    for (auto& morph : pSource->morphs)
        if (_stricmp(morph.name.c_str(), name) == 0)
            return &morph;
    return nullptr;
}

// per-(source, morph) mapping data Depends only on the source's modelToVAnim, so every morph of one
// source gets the same maps - built once per source and shared.
struct MorphMaps {
    std::vector<int> mapcount;          // per source vertex
    std::vector<std::vector<int>> map;  // per source vertex -> model verts
};

// Uniform-grid accelerator for the vertex-anim nearest-neighbor search. Every query scans the cells
// its sphere touches, widened past float rounding, so no candidate can be missed; each candidate
// then passes the same exact float test and comes out in ascending index order, so the list matches
// a brute-force scan.
class VertexGrid {
public:
    explicit VertexGrid(const std::vector<LodVertex>& verts) : m_verts(verts) {
        std::vector<std::pair<Cell, int>> keyed(verts.size());
        for (size_t k = 0; k < verts.size(); ++k)
            keyed[k] = {CellOf(verts[k].position), static_cast<int>(k)};
        std::sort(keyed.begin(), keyed.end(), [](const auto& a, const auto& b) {
            if (a.first.x != b.first.x) return a.first.x < b.first.x;
            if (a.first.y != b.first.y) return a.first.y < b.first.y;
            if (a.first.z != b.first.z) return a.first.z < b.first.z;
            return a.second < b.second;
        });
        m_order.resize(keyed.size());
        m_cells.reserve(keyed.size());
        for (size_t i = 0; i < keyed.size(); ++i) {
            m_order[i] = keyed[i].second;
            if (i == 0 || !(keyed[i].first == keyed[i - 1].first))
                m_cells[keyed[i].first] = {static_cast<int>(i), 0};
            m_cells[keyed[i].first].second++;
        }
    }

    void Gather(const Vector3& p, float radius, std::vector<int>& out) const {
        out.clear();
        const float r2 = radius * radius;
        const float margin = radius + (std::fabs(p.x) + std::fabs(p.y) + std::fabs(p.z) + radius) * 1e-5f;
        const Cell lo = CellOf({p.x - margin, p.y - margin, p.z - margin});
        const Cell hi = CellOf({p.x + margin, p.y + margin, p.z + margin});
        for (int32_t z = lo.z; z <= hi.z; ++z) {
            for (int32_t y = lo.y; y <= hi.y; ++y) {
                for (int32_t x = lo.x; x <= hi.x; ++x) {
                    auto it = m_cells.find(Cell{x, y, z});
                    if (it == m_cells.end())
                        continue;
                    const int* k = &m_order[it->second.first];
                    for (const int* e = k + it->second.second; k < e; ++k) {
                        float ddx = p.x - m_verts[*k].position.x;
                        float ddy = p.y - m_verts[*k].position.y;
                        float ddz = p.z - m_verts[*k].position.z;
                        if (ddx * ddx + ddy * ddy + ddz * ddz <= r2)
                            out.push_back(*k);
                    }
                }
            }
        }
        std::sort(out.begin(), out.end());
    }

private:
    static constexpr float kCellSize = kMaxVAnimDist / 4.0f;
    struct Cell {
        int32_t x, y, z;
        bool operator==(const Cell& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct CellHash {
        size_t operator()(const Cell& c) const {
            uint64_t h = static_cast<uint32_t>(c.x) * 73856093ull;
            h ^= static_cast<uint64_t>(static_cast<uint32_t>(c.y)) * 19349663ull;
            h ^= static_cast<uint64_t>(static_cast<uint32_t>(c.z)) * 83492791ull;
            return static_cast<size_t>(h ^ (h >> 32));
        }
    };
    static Cell CellOf(const Vector3& p) {
        return Cell{static_cast<int32_t>(std::floor(p.x / kCellSize)),
                    static_cast<int32_t>(std::floor(p.y / kCellSize)),
                    static_cast<int32_t>(std::floor(p.z / kCellSize))};
    }

    const std::vector<LodVertex>& m_verts;
    std::vector<int> m_order;                                         // vertex ids, cell-grouped
    std::unordered_map<Cell, std::pair<int, int>, CellHash> m_cells;  // cell -> (start, count)
};

// Pin the root LOD's vertices to the source vertex they were actually built from. The spatial
// search below cannot tell two coincident vertices apart: it awards both to whichever source vertex
// it reached first and drops the other's delta entirely, so a flex that should pull the pair apart
// moves them together. A negative pinned distance keeps the search off them; verts only a lower LOD
// introduced have no root-LOD counterpart and are left to it.
static bool PinRootLodVertices(const src::Source* pVSource, const Model& lodModel,
                        std::vector<int>& pModelToVAnim, std::vector<float>& imapdist) {
    if (lodModel.lodSources.empty() || lodModel.lodSources[0] != pVSource)
        return false;
    if (lodModel.meshVertIndexMaps.empty())
        return false;
    const std::vector<int>& srcToMesh = lodModel.meshVertIndexMaps[0];
    if (srcToMesh.size() != pVSource->globalVertices.size())
        return false;

    for (int mi = 0; mi < pVSource->nummeshes; ++mi) {
        const int matID = pVSource->meshindex[mi];
        if (matID < 0 || matID >= static_cast<int>(lodModel.meshes.size()))
            continue;
        const src::SrcMesh& srcMesh = pVSource->mesh[matID];
        const int base = lodModel.meshes[matID].vertexoffset;
        for (int v = 0; v < srcMesh.numvertices; ++v) {
            const int nSrcID = srcMesh.vertexoffset + v;
            if (nSrcID < 0 || nSrcID >= static_cast<int>(srcToMesh.size()))
                continue;
            const int modelVert = base + srcToMesh[nSrcID];
            if (modelVert < 0 || modelVert >= static_cast<int>(pModelToVAnim.size()))
                continue;
            pModelToVAnim[modelVert] = nSrcID;
            imapdist[modelVert] = -1.0f; // no candidate can beat this
        }
    }
    return true;
}

// new-style path (positions/normals from m_GlobalVertices)
static void BuildModelToVAnimMap(const src::Source* pVSource, const Model& lodModel,
                          std::vector<int>& pModelToVAnim) {
    const size_t nModelVerts = lodModel.vertices.size();
    std::vector<float> imapdist(nModelVerts, 1E30f);
    std::vector<float> imapdot(nModelVerts, -1.0f);
    pModelToVAnim.assign(nModelVerts, -1);

    { PULSE_PERF("remap vanim", "    pin root lod");
      PinRootLodVertices(pVSource, lodModel, pModelToVAnim, imapdist); }

    int nError = 0;
    float flErrorDist = 0.0f;
    std::vector<int> candidates;
    float searchRadius = kMaxVAnimDist;
    pulse::perf::Timer tGrid("remap vanim", "    grid build");
    const VertexGrid grid(lodModel.vertices);
    tGrid.Stop();

    const size_t nSrcVerts = pVSource->globalVertices.size();
    for (size_t j = 0; j < nSrcVerts; ++j) {
        const Vector3& vecModelPos = pVSource->globalVertices[j].position;
        const Vector3& vecModelNormal = pVSource->globalVertices[j].normal;

        // sphere-tree candidate gather: delta = searchCenter - point,
        // float LengthSqr <= radius^2 (SpheresIntersect, radiusSum = radius)
        auto gather = [&](float radius) { grid.Gather(vecModelPos, radius, candidates); };

        gather(searchRadius);
        while (candidates.empty() && searchRadius < kMaxVAnimDist) {
            searchRadius = (kMaxVAnimDist < searchRadius * 2.0f) ? kMaxVAnimDist
                                                                 : searchRadius * 2.0f;
            gather(searchRadius);
        }
        {
            float shrunk = searchRadius * 0.95f;
            float floorRadius = 0.001f * kMaxVAnimDist;
            searchRadius = (floorRadius > shrunk) ? floorRadius : shrunk;
        }

        float flMinDist = 1E30f;
        for (int index : candidates) {
            const LodVertex& vertex = lodModel.vertices[index];
            // VectorSubtract(vertex.position, vecModelPos) + LengthSqr
            const Vector3 offset{vertex.position.x - vecModelPos.x,
                                 vertex.position.y - vecModelPos.y,
                                 vertex.position.z - vecModelPos.z};
            const float flDist = DotProduct(offset, offset);
            const float flDot = DotProduct(vertex.normal, vecModelNormal);

            if (flDist < flMinDist)
                flMinDist = flDist;

            // smallest distance wins; distance tie -> biggest dot; both tie ->
            // lowest source index (j ascending does that implicitly)
            if (flDist < imapdist[index] || (flDist == imapdist[index] && flDot > imapdot[index])) {
                imapdist[index] = flDist;
                imapdot[index] = flDot;
                pModelToVAnim[index] = static_cast<int>(j);
            }
        }

        if (flMinDist > 0.01) {
            nError++;
            float e = sqrtf(flMinDist);
            flErrorDist += (e < kMaxVAnimDist) ? e : kMaxVAnimDist;
        }
    }

    if (nError) {
        pulse::diag::Warnf("unmatched vertex anims %d (%.2f)\n", nError,
                     flErrorDist / nError);
    }
}

static void BuildVAnimMap(const src::Source* pVSource, MorphMaps& maps,
                   const std::vector<int>& pModelToVAnim) {
    const size_t nSrcVerts = pVSource->vertex.size();
    maps.mapcount.assign(nSrcVerts, 0);
    for (size_t j = 0; j < pModelToVAnim.size(); ++j)
        if (pModelToVAnim[j] != -1)
            maps.mapcount[pModelToVAnim[j]]++;

    maps.map.assign(nSrcVerts, {});
    for (size_t j = 0; j < pModelToVAnim.size(); ++j)
        if (pModelToVAnim[j] != -1)
            maps.map[pModelToVAnim[j]].push_back(static_cast<int>(j));
}

// C qsort comparator; ties break by load order, which is the allocation order.
struct FlexSortEntry {
    FlexKey* key;
    int sourceOrder;
};

static int FlexKeysSortFunc(const void* pv1, const void* pv2) {
    const FlexSortEntry* k1 = static_cast<const FlexSortEntry*>(pv1);
    const FlexSortEntry* k2 = static_cast<const FlexSortEntry*>(pv2);
    if (k1->sourceOrder != k2->sourceOrder)
        return k1->sourceOrder - k2->sourceOrder;
    return _stricmp(k1->key->animationname.c_str(), k2->key->animationname.c_str());
}

bool RemapVertexAnimations(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    if (m.flexkeys.empty())
        return true;

    pulse::perf::Timer tMaps("remap vanim", "build vertex maps");
    // sort flexkeys by (source, animationname) - SortFlexKeys
    std::vector<FlexSortEntry> sorted;
    sorted.reserve(m.flexkeys.size());
    for (FlexKey& key : m.flexkeys) {
        int order = 0;
        for (size_t s = 0; s < ctx.in->sources.size(); ++s) {
            if (ctx.in->sources[s].get() == key.source) {
                order = static_cast<int>(s);
                break;
            }
        }
        sorted.push_back({&key, order});
    }
    if (!sorted.empty())
        qsort(sorted.data(), sorted.size(), sizeof(FlexSortEntry), FlexKeysSortFunc);

    // build the per-source model map + per-morph vanim maps. Which morphs get
    // an entry is what decides whether a key emits deltas below, so that stays
    // per morph; only the map payload is shared (std::map nodes are stable).
    std::map<const src::Source*, MorphMaps> sourceMaps;
    std::map<const src::SrcMorphAnim*, const MorphMaps*> morphMaps;
    src::Source* pVLastSource = nullptr;
    std::vector<int> modelToVAnim;

    for (int i = 0; i < static_cast<int>(sorted.size()); ++i) {
        FlexKey* pFlexKey = sorted[i].key;
        src::Source* pVSource = pFlexKey->source;
        src::SrcMorphAnim* pVSourceAnim;
        { PULSE_PERF("remap vanim", "  find morph");
          pVSourceAnim = FindSourceMorph(pVSource, pFlexKey->animationname.c_str()); }
        if (!pVSourceAnim)
            continue;

        if (pFlexKey->imodel < 0 || pFlexKey->imodel >= static_cast<int>(m.models.size()))
            continue;
        const Model& lodModel = m.models[pFlexKey->imodel];
        if (lodModel.vertices.empty())
            continue; // no m_pLodData

        if (pVSource != pVLastSource) {
            PULSE_PERF("remap vanim", "  BuildModelToVAnimMap");
            BuildModelToVAnimMap(pVSource, lodModel, modelToVAnim);
            pVLastSource = pVSource;
        }

        auto ins = morphMaps.emplace(pVSourceAnim, nullptr);
        if (!ins.second)
            continue; // already built for this morph

        MorphMaps& shared = sourceMaps[pVSource];
        if (shared.mapcount.empty()) {
            PULSE_PERF("remap vanim", "  BuildVAnimMap");
            BuildVAnimMap(pVSource, shared, modelToVAnim);
        }
        ins.first->second = &shared;
    }

    tMaps.Stop();
    PULSE_PERF("remap vanim", "remap deltas");
    // remap each key's deltas onto its model's vertices (original key order)
    int nNumMoved = 0;
    int nSkippedUnmapped = 0;
    size_t nMaxModelVerts = 0;
    for (const Model& model : m.models)
        if (model.vertices.size() > nMaxModelVerts)
            nMaxModelVerts = model.vertices.size();
    // collisions across models are part of the counted behavior
    std::vector<uint8_t> pDoesMove(nMaxModelVerts, 0);

    for (FlexKey& key : m.flexkeys) {
        src::SrcMorphAnim* pVSourceAnim = FindSourceMorph(key.source, key.animationname.c_str());
        if (!pVSourceAnim)
            continue;
        auto it = morphMaps.find(pVSourceAnim);
        if (it == morphMaps.end() || it->second->mapcount.empty())
            continue;
        const MorphMaps& maps = *it->second;

        key.vanimtype = kVertAnimNormal; // AllocateDestVAnim default
        key.vanim.clear();

        for (const src::SrcVertAnim& srcVA : pVSourceAnim->vanims) {
            if (srcVA.vertex < 0 || srcVA.vertex >= static_cast<int>(maps.mapcount.size())) {
                nSkippedUnmapped++;
                continue;
            }
            if (!maps.mapcount[srcVA.vertex])
                continue;

            // tiny-delta skip - float16 min value clamp
            float p2 = srcVA.pos.x * srcVA.pos.x + srcVA.pos.y * srcVA.pos.y +
                       srcVA.pos.z * srcVA.pos.z;
            float n2 = srcVA.normal.x * srcVA.normal.x + srcVA.normal.y * srcVA.normal.y +
                       srcVA.normal.z * srcVA.normal.z;
            if (p2 <= (0.001f * 0.001f) && n2 <= 0.001f && srcVA.wrinkle <= 0.001f)
                continue;

            // $eyelid split only - an unsplit key keeps the delta and whatever
            // balance the mesh painted
            float side = 0.0f, scale = 1.0f;
            if (key.split != 0.0f) {
                ComputeSideAndScale(key, key.source->vertex[srcVA.vertex].position.x, &side,
                                    &scale);
                if (scale <= 0.0f)
                    continue;
            }

            for (int modelVert : maps.map[srcVA.vertex]) {
                src::SrcVertAnim dst = srcVA;
                dst.vertex = modelVert;
                if (key.split != 0.0f) {
                    dst.pos.x *= scale;
                    dst.pos.y *= scale;
                    dst.pos.z *= scale;
                    dst.normal.x *= scale;
                    dst.normal.y *= scale;
                    dst.normal.z *= scale;
                    dst.wrinkle *= scale;
                    dst.side = side;
                }

                if (dst.wrinkle != 0.0f)
                    key.vanimtype = kVertAnimWrinkle;

                if (modelVert < 0 || modelVert >= static_cast<int>(pDoesMove.size())) {
                    if (err) *err = "vertex animation '" + key.animationname + "' mapped to out-of-range vertex";
                    return false;
                }
                if (!pDoesMove[modelVert]) {
                    pDoesMove[modelVert] = 1;
                    nNumMoved++;
                }

                key.vanim.push_back(dst);
            }
        }
    }

    if (nNumMoved > lim::kBudgetFlexMorphVerts) {
        if (err) *err = "flexmorphverts budget exceeded: " + std::to_string(nNumMoved) +
                        " flexed verts, budget " + std::to_string(lim::kBudgetFlexMorphVerts);
        return false;
    }
    if (nNumMoved > lim::kMaxFlexVerts) {
        if (err) *err = "too many flexed verts " + std::to_string(nNumMoved) + " (" +
                        std::to_string(lim::kMaxFlexVerts) + ")";
        return false;
    }
    if (nNumMoved > 0)
        std::printf("Max flex verts %d\n", nNumMoved);

    if (nSkippedUnmapped > 0) {
        std::fprintf(stderr, 
                     "warning: skipped %d flex vertex deltas with no matching model vertex\n",
                     nSkippedUnmapped);
    }
    return true;
}

// ---------------------------------------------------------------------------
// $flexcullmethod - CullUnreferencedFlexes / CullOrphanFlex / CullOrphanFlexDescs.
//
// Runs at the very end of the compile stage: RemapVertexAnimations has filled FlexKey::vanim and
// the eyeball/mouth flexdescs are resolved.
//
// Duplicates: merge flex controllers whose names collide case-insensitively -
// the AddCombination path matches with strcmp, so a rig naming a control that
// the script also declares under different casing registers it twice - and drop
// a flexrule that repeats an earlier rule's target. Nothing unused is removed.
//
// Aggressive: the above, then three reachability culls in stock studiomdl's order: delta shapes (a
// morph no rule, eyeball or mouth can reach), rules and their controllers (nothing behind them
// moves a vertex), then the flexdescs left unreferenced by either.
//
// Rules_only (the default): aggressive with every flex controller held live, so
// the orphan rules go but the slider set stays whole.
// ---------------------------------------------------------------------------

// apply an old->new controller map to everything that stores a controller index
// outside the rule streams: the UI remap records and the bone morph drivers
// (PruneFlexDriverBones resolved those against the pre-cull table)
static void RemapControllerRefs(CompiledModel& m, const std::vector<int>& map) {
    auto mapCtrl = [&map](int c) {
        return (c >= 0 && c < static_cast<int>(map.size())) ? map[c] : c;
    };
    for (source::ControllerRemap& remap : m.flexControllerRemaps) {
        remap.index = mapCtrl(remap.index);
        remap.leftIndex = mapCtrl(remap.leftIndex);
        remap.rightIndex = mapCtrl(remap.rightIndex);
        remap.multiIndex = mapCtrl(remap.multiIndex);
        remap.blinkController = mapCtrl(remap.blinkController);
        remap.eyesUpDownFlexController = mapCtrl(remap.eyesUpDownFlexController);
    }
    for (BoneFlexDriver& d : m.boneflexdrivers)
        for (BoneFlexDriverControl& c : d.controls)
            c.flexControllerIndex = mapCtrl(c.flexControllerIndex);
}

// "duplicates" half: same-name controllers collapse onto the first of them, and
// a rule repeating a target an earlier rule already drives is dropped.
static void CullDuplicateFlex(Ctx& ctx) {
    CompiledModel& m = *ctx.out;

    // controllers: first entry of each name survives, the rest fold onto it
    std::vector<int> ctrlMap(m.flexcontrollers.size(), -1);
    std::vector<FlexController> kept;
    for (size_t c = 0; c < m.flexcontrollers.size(); ++c) {
        int survivor = -1;
        for (size_t k = 0; k < kept.size(); ++k) {
            if (_stricmp(kept[k].name.c_str(), m.flexcontrollers[c].name.c_str()) == 0) {
                survivor = static_cast<int>(k);
                break;
            }
        }
        if (survivor < 0) {
            survivor = static_cast<int>(kept.size());
            kept.push_back(m.flexcontrollers[c]);
        } else {
            std::printf("Culling duplicate flex controller \"%s\"\n",
                        m.flexcontrollers[c].name.c_str());
        }
        ctrlMap[c] = survivor;
    }

    if (kept.size() != m.flexcontrollers.size()) {
        // validate every op stream before touching any of them - a half-remapped
        // set of rules against an uncompacted table points at the wrong sliders
        bool ok = true;
        for (FlexRule& rule : m.flexrules)
            if (!VisitRuleControllerRefs(rule, [](int c) { return c; })) {
                ok = false;
                break;
            }
        if (!ok) {
            pulse::diag::Warnf("$flexcullmethod: unexpected flexrule op layout; "
                                 "keeping duplicate flex controllers\n");
        } else {
            for (FlexRule& rule : m.flexrules) {
                VisitRuleControllerRefs(rule, [&ctrlMap](int c) {
                    return (c >= 0 && c < static_cast<int>(ctrlMap.size())) ? ctrlMap[c] : c;
                });
            }
            RemapControllerRefs(m, ctrlMap);
            std::printf("Culled %d duplicate flex controller(s).\n",
                        static_cast<int>(m.flexcontrollers.size() - kept.size()));
            m.flexcontrollers.swap(kept);
        }
    }

    // rules: drop a byte-identical duplicate (a reprocess artifact). A different
    // op stream for the same desc is a staged rule - the later one reads the
    // earlier's result via %desc, so both are reachable and evaluated in order.
    size_t before = m.flexrules.size();
    std::vector<FlexRule> keptRules;
    for (FlexRule& rule : m.flexrules) {
        bool dup = false;
        for (const FlexRule& k : keptRules) {
            if (k.flex != rule.flex || k.ops.size() != rule.ops.size())
                continue;
            bool same = true;
            for (size_t i = 0; i < k.ops.size(); ++i)
                if (k.ops[i].op != rule.ops[i].op || k.ops[i].d.index != rule.ops[i].d.index) {
                    same = false;
                    break;
                }
            if (same) { dup = true; break; }
        }
        if (dup) {
            const char* facs = (rule.flex >= 0 && rule.flex < static_cast<int>(m.flexdescs.size()))
                                   ? m.flexdescs[rule.flex].name.c_str() : "?";
            std::printf("Culling duplicate flex rule \"%s\"\n", facs);
            continue;
        }
        keptRules.push_back(std::move(rule));
    }
    m.flexrules.swap(keptRules);
    if (m.flexrules.size() != before) {
        std::printf("Culled %d duplicate flex rule(s).\n",
                    static_cast<int>(before - m.flexrules.size()));
    }
}

// CullUnreferencedFlexes: a delta shape whose flexdesc no rule drives or
// reads, and no eyeball or mouth names, animates vertices nothing can ever
// reach - it only inflates the .mdl.
static void CullUnreferencedDeltas(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    if (m.flexkeys.empty())
        return;

    std::vector<uint8_t> usedDesc(m.flexdescs.size(), 0);
    auto markDesc = [&usedDesc](int d) {
        if (d >= 0 && d < static_cast<int>(usedDesc.size()))
            usedDesc[d] = 1;
    };

    for (const FlexRule& rule : m.flexrules) {
        markDesc(rule.flex);
        for (const FlexOp& op : rule.ops)
            if (op.op == kOpFetch2)
                markDesc(op.d.index);
    }
    for (const Eyeball& eye : m.eyeballs) {
        markDesc(eye.upperlidflexdesc);
        markDesc(eye.lowerlidflexdesc);
        for (int k = 0; k < 3; ++k) {
            markDesc(eye.upperflexdesc[k]);
            markDesc(eye.lowerflexdesc[k]);
        }
    }
    for (const Mouth& mouth : m.mouths)
        markDesc(mouth.flexdesc);

    std::vector<FlexKey> kept;
    kept.reserve(m.flexkeys.size());
    for (FlexKey& key : m.flexkeys) {
        const bool live =
            (key.flexdesc >= 0 && key.flexdesc < static_cast<int>(usedDesc.size()) &&
             usedDesc[key.flexdesc]) ||
            (key.flexpair > 0 && key.flexpair < static_cast<int>(usedDesc.size()) &&
             usedDesc[key.flexpair]);
        if (!live) {
            std::printf("Culling unused flex morph \"%s\"\n", key.animationname.c_str());
            continue;
        }
        kept.push_back(std::move(key));
    }
    // unconditional: `kept` owns the moved-from vanims either way
    const int culled = static_cast<int>(m.flexkeys.size() - kept.size());
    m.flexkeys.swap(kept);
    if (culled > 0)
        std::printf("Culled %d unused flex morph(s).\n", culled);
}

// CullOrphanFlex: drop the rules and controllers with no backing delta
// vertices, so a body that dropped its facial geometry no longer ships phantom
// sliders and rules (an auto "nofacial").
//
// keepControllers ("rules_only"): cull the orphan rules exactly the same way,
// but hold every flex controller live so the slider set the script and the rig
// declared ships whole - code driving a controller by name still finds it.
static void CullOrphanRulesAndControllers(Ctx& ctx, bool keepControllers) {
    CompiledModel& m = *ctx.out;
    if (m.flexrules.empty() && m.flexcontrollers.empty())
        return;

    // 1. live flexdescs: backed by delta verts, or named by an eyeball/mouth
    std::vector<uint8_t> descLive(m.flexdescs.size(), 0);
    auto markDesc = [&descLive](int d) {
        if (d >= 0 && d < static_cast<int>(descLive.size()))
            descLive[d] = 1;
    };
    for (const FlexKey& key : m.flexkeys) {
        if (key.vanim.empty())
            continue;
        markDesc(key.flexdesc);
        if (key.flexpair > 0)
            markDesc(key.flexpair);
    }
    for (const Eyeball& eye : m.eyeballs) {
        markDesc(eye.upperlidflexdesc);
        markDesc(eye.lowerlidflexdesc);
        for (int k = 0; k < 3; ++k) {
            markDesc(eye.upperflexdesc[k]);
            markDesc(eye.lowerflexdesc[k]);
        }
    }
    for (const Mouth& mouth : m.mouths)
        markDesc(mouth.flexdesc);

    // 2. live rules (fixpoint): live if the output desc is live; a live rule
    //    keeps every desc it FETCH2s as an input, which can enable more rules
    std::vector<uint8_t> ruleLive(m.flexrules.size(), 0);
    for (bool changed = true; changed;) {
        changed = false;
        for (size_t r = 0; r < m.flexrules.size(); ++r) {
            if (ruleLive[r])
                continue;
            const FlexRule& rule = m.flexrules[r];
            if (rule.flex < 0 || rule.flex >= static_cast<int>(descLive.size()) ||
                !descLive[rule.flex])
                continue;
            ruleLive[r] = 1;
            changed = true;
            for (const FlexOp& op : rule.ops)
                if (op.op == kOpFetch2)
                    markDesc(op.d.index);
        }
    }

    // 3. live controllers: referenced by a live rule (all of them if the method
    //    is "rules_only" - the walk still runs, it validates the op streams)
    std::vector<uint8_t> ctrlLive(m.flexcontrollers.size(), keepControllers ? 1 : 0);
    for (size_t r = 0; r < m.flexrules.size(); ++r) {
        if (!ruleLive[r])
            continue;
        if (!VisitRuleControllerRefs(m.flexrules[r], [&ctrlLive](int c) {
                if (c >= 0 && c < static_cast<int>(ctrlLive.size()))
                    ctrlLive[c] = 1;
                return c;
            })) {
            pulse::diag::Warnf("$flexcullmethod: unexpected flexrule op layout; "
                                 "skipping the orphan flex cull\n");
            return;
        }
    }

    // 3b. a bone morph driver reaches its controller without any rule, and its resolved index has
    // to stay valid
    for (const BoneFlexDriver& d : m.boneflexdrivers)
        for (const BoneFlexDriverControl& c : d.controls)
            if (c.flexControllerIndex >= 0 &&
                c.flexControllerIndex < static_cast<int>(ctrlLive.size()))
                ctrlLive[c.flexControllerIndex] = 1;

    // 3c. keep each flex-controller remap whole: if any of its slider
    //     controllers is live, keep them all (+ eyes/blink helpers) so its UI
    //     record stays valid
    for (const source::ControllerRemap& remap : m.flexControllerRemaps) {
        const int sliders[4] = {remap.index, remap.leftIndex, remap.rightIndex,
                                remap.multiIndex};
        bool anyLive = false;
        for (int s : sliders)
            if (s >= 0 && s < static_cast<int>(ctrlLive.size()) && ctrlLive[s])
                anyLive = true;
        if (!anyLive)
            continue;
        for (int s : sliders)
            if (s >= 0 && s < static_cast<int>(ctrlLive.size()))
                ctrlLive[s] = 1;
        if (remap.eyesUpDownFlexController >= 0 &&
            remap.eyesUpDownFlexController < static_cast<int>(ctrlLive.size()))
            ctrlLive[remap.eyesUpDownFlexController] = 1;
        if (remap.blinkController >= 0 &&
            remap.blinkController < static_cast<int>(ctrlLive.size()))
            ctrlLive[remap.blinkController] = 1;
    }

    // 3d. eyes_updown / eyes_rightleft are looked up by name by the eyeball code
    //     and carry no delta shape, so nothing above ever marks them live. Keep
    //     them whenever the model has an eyeball; a model with no $eyeball has
    //     nothing to read them and they cull like any other orphan.
    if (!m.eyeballs.empty()) {
        for (size_t c = 0; c < m.flexcontrollers.size(); ++c) {
            const char* name = m.flexcontrollers[c].name.c_str();
            if (_stricmp(name, "eyes_updown") == 0 || _stricmp(name, "eyes_rightleft") == 0)
                ctrlLive[c] = 1;
        }
    }

    // 4. compact the live controllers, building the old->new map
    std::vector<int> ctrlMap(m.flexcontrollers.size(), -1);
    std::vector<FlexController> keptCtrl;
    for (size_t c = 0; c < m.flexcontrollers.size(); ++c) {
        if (!ctrlLive[c]) {
            std::printf("Culling orphan flex controller \"%s\"\n",
                        m.flexcontrollers[c].name.c_str());
            continue;
        }
        ctrlMap[c] = static_cast<int>(keptCtrl.size());
        keptCtrl.push_back(m.flexcontrollers[c]);
    }

    // 5. remap + compact the live rules
    std::vector<FlexRule> keptRules;
    for (size_t r = 0; r < m.flexrules.size(); ++r) {
        if (!ruleLive[r]) {
            const int flex = m.flexrules[r].flex;
            const char* facs = (flex >= 0 && flex < static_cast<int>(m.flexdescs.size()))
                                   ? m.flexdescs[flex].name.c_str() : "?";
            std::printf("Culling orphan flex rule \"%s\"\n", facs);
            continue;
        }
        VisitRuleControllerRefs(m.flexrules[r], [&ctrlMap](int c) {
            return (c >= 0 && c < static_cast<int>(ctrlMap.size())) ? ctrlMap[c] : c;
        });
        keptRules.push_back(std::move(m.flexrules[r]));
    }

    // 6. remap the UI records + bone drivers, then drop the fully-dead records
    RemapControllerRefs(m, ctrlMap);
    for (size_t k = 0; k < m.flexControllerRemaps.size();) {
        const source::ControllerRemap& remap = m.flexControllerRemaps[k];
        if (remap.index < 0 && remap.leftIndex < 0 && remap.rightIndex < 0 &&
            remap.multiIndex < 0) {
            m.flexControllerRemaps.erase(m.flexControllerRemaps.begin() + k);
            continue;
        }
        ++k;
    }

    const int culledRules = static_cast<int>(m.flexrules.size() - keptRules.size());
    const int culledCtrl = static_cast<int>(m.flexcontrollers.size() - keptCtrl.size());
    m.flexrules.swap(keptRules);
    m.flexcontrollers.swap(keptCtrl);
    if (culledRules > 0 || culledCtrl > 0) {
        std::printf("Culled %d orphan flex rule(s) and %d flex controller(s).\n", culledRules,
                    culledCtrl);
    }
}

// CullOrphanFlexDescs: the culls above only shrink the referencing
// arrays, they never renumber the desc space - so a desc either cull left
// unreferenced would still ship. Slot 0 is always kept: a remapped flexpair must
// never become 0, which flexpair reads as "no pair".
static void CullOrphanFlexDescs(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    if (m.flexdescs.empty())
        return;

    std::vector<uint8_t> descLive(m.flexdescs.size(), 0);
    auto markDesc = [&descLive](int d) {
        if (d >= 0 && d < static_cast<int>(descLive.size()))
            descLive[d] = 1;
    };
    markDesc(0);

    // a flexkey keeps its desc alive only if it has backing delta verts - the
    // writer only emits an mstudioflex_t for a key that lands verts in a mesh,
    // so a vert-less one never references a written desc
    for (const FlexKey& key : m.flexkeys) {
        if (key.vanim.empty())
            continue;
        markDesc(key.flexdesc);
        if (key.flexpair > 0)
            markDesc(key.flexpair);
    }
    for (const FlexRule& rule : m.flexrules) {
        markDesc(rule.flex);
        for (const FlexOp& op : rule.ops)
            if (op.op == kOpFetch2)
                markDesc(op.d.index);
    }
    for (const Eyeball& eye : m.eyeballs) {
        markDesc(eye.upperlidflexdesc);
        markDesc(eye.lowerlidflexdesc);
        for (int k = 0; k < 3; ++k) {
            markDesc(eye.upperflexdesc[k]);
            markDesc(eye.lowerflexdesc[k]);
        }
    }
    for (const Mouth& mouth : m.mouths)
        markDesc(mouth.flexdesc);

    std::vector<int> descMap(m.flexdescs.size(), -1);
    std::vector<FlexDesc> kept;
    for (size_t d = 0; d < m.flexdescs.size(); ++d) {
        if (!descLive[d]) {
            std::printf("Culling orphan flex desc \"%s\"\n", m.flexdescs[d].name.c_str());
            continue;
        }
        descMap[d] = static_cast<int>(kept.size());
        kept.push_back(m.flexdescs[d]);
    }
    if (kept.size() == m.flexdescs.size())
        return;

    auto mapDesc = [&descMap](int d) {
        return (d >= 0 && d < static_cast<int>(descMap.size())) ? descMap[d] : d;
    };
    // a culled desc (-1) only ever comes from a vert-less flexkey that emits no
    // flex; leave the stale field alone rather than stamp a -1 into it
    for (FlexKey& key : m.flexkeys) {
        const int nd = mapDesc(key.flexdesc);
        if (nd >= 0)
            key.flexdesc = nd;
        if (key.flexpair > 0) {
            const int np = mapDesc(key.flexpair);
            if (np >= 0)
                key.flexpair = np;
        }
    }
    for (FlexRule& rule : m.flexrules) {
        rule.flex = mapDesc(rule.flex);
        for (FlexOp& op : rule.ops)
            if (op.op == kOpFetch2)
                op.d.index = mapDesc(op.d.index);
    }
    for (Eyeball& eye : m.eyeballs) {
        eye.upperlidflexdesc = mapDesc(eye.upperlidflexdesc);
        eye.lowerlidflexdesc = mapDesc(eye.lowerlidflexdesc);
        for (int k = 0; k < 3; ++k) {
            eye.upperflexdesc[k] = mapDesc(eye.upperflexdesc[k]);
            eye.lowerflexdesc[k] = mapDesc(eye.lowerflexdesc[k]);
        }
    }
    for (Mouth& mouth : m.mouths)
        mouth.flexdesc = mapDesc(mouth.flexdesc);

    std::printf("Culled %d orphan flex desc(s).\n",
                static_cast<int>(m.flexdescs.size() - kept.size()));
    m.flexdescs.swap(kept);
}

void CullFlex(Ctx& ctx) {
    const FlexCullMethod method = ctx.in->flexCullMethod;
    if (method == FlexCullMethod::None)
        return;

    CullDuplicateFlex(ctx);
    if (method != FlexCullMethod::Aggressive && method != FlexCullMethod::RulesOnly)
        return;

    CullUnreferencedDeltas(ctx);
    CullOrphanRulesAndControllers(ctx, method == FlexCullMethod::RulesOnly);
    CullOrphanFlexDescs(ctx);
}

} // namespace pulse::compile::detail
