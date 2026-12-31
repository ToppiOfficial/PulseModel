// meshedit.cpp - $rendermesh edit options. See meshedit.h.

#include "strcompat.h"
#include "common/diagnostic.h"

#include "source/meshedit.h"

#include <algorithm>
#include <filesystem>
#include <iterator>
#include <limits>
#include <set>
#include <tuple>
#include <vector>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "math/math.h"
#include "meshoptimizer.h"
#include "perf.h"
#include "pulselimits.h"

namespace pulse::source {

namespace pm = pulse::math;
namespace lim = pulse::limits;

MorphClone CloneMorph(Source& src, const std::string& from, const std::string& to) {
    const auto find = [](const auto& entries, const std::string& name) {
        return std::find_if(entries.begin(), entries.end(), [&](const auto& entry) {
            return _stricmp(entry.name.c_str(), name.c_str()) == 0;
        });
    };
    const auto original = find(src.morphs, from);
    if (original == src.morphs.end())
        return MorphClone::NoMorph;
    if (find(src.morphs, to) != src.morphs.end())
        return MorphClone::NameTaken;

    SrcMorphAnim copy = *original;
    copy.name = to;
    src.morphs.push_back(std::move(copy));

    SrcFlexKey key;
    if (const auto found = find(src.flexkeys, from); found != src.flexkeys.end())
        key = *found;
    key.name = to;
    key.stereo = false;
    src.flexkeys.push_back(std::move(key));
    return MorphClone::Cloned;
}

void ApplyWrinkleScales(Source& src, std::vector<WrinkleScaleOption>& opts) {
    for (WrinkleScaleOption& w : opts) {
        SrcMorphAnim* morph = nullptr;
        for (SrcMorphAnim& m : src.morphs)
            if (_stricmp(m.name.c_str(), w.shape.c_str()) == 0) { morph = &m; break; }
        if (!morph)
            continue;
        w.matched = true;

        // Valve Vector::Length (float accumulate + sqrtf), as the DMX path uses
        float maxDeflection = 0.0f;
        for (const SrcVertAnim& va : morph->vanims) {
            const float d = sqrtf(va.pos.x * va.pos.x + va.pos.y * va.pos.y + va.pos.z * va.pos.z);
            if (d > maxDeflection)
                maxDeflection = d;
        }
        if (w.scale == 0.0f || maxDeflection == 0.0f) {
            for (SrcVertAnim& va : morph->vanims)
                va.wrinkle = 0.0f;
            continue;
        }
        const double invMax = static_cast<double>(w.scale) / static_cast<double>(maxDeflection);
        for (SrcVertAnim& va : morph->vanims) {
            const float d = sqrtf(va.pos.x * va.pos.x + va.pos.y * va.pos.y + va.pos.z * va.pos.z);
            va.wrinkle = static_cast<float>(static_cast<double>(d) * invMax);
        }
    }
}

namespace {

// Unsigned key that sorts like the float: -0 and +0 share one key, NaN sorts last.
uint32_t FloatOrderKey(float f) {
    if (std::isnan(f))
        return 0xffffffffu;
    if (f == 0.0f)
        f = 0.0f;
    uint32_t bits;
    std::memcpy(&bits, &f, sizeof(bits));
    return (bits & 0x80000000u) ? ~bits : bits | 0x80000000u;
}

// One id per distinct vertex position, ascending in (x, y, z) order, so ids sort
// and group exactly like a std::map<std::tuple<float, float, float>> key would.
std::vector<int> PositionIds(const Source& src, int& count) {
    struct Key {
        uint32_t x, y, z;
        int vertex;
        bool SamePosition(const Key& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    const size_t n = src.vertex.size();
    std::vector<Key> keys(n);
    for (size_t i = 0; i < n; ++i) {
        const Vector3& p = src.vertex[i].position;
        keys[i] = {FloatOrderKey(p.x), FloatOrderKey(p.y), FloatOrderKey(p.z), static_cast<int>(i)};
    }
    std::sort(keys.begin(), keys.end(), [](const Key& a, const Key& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.z < b.z;
    });
    std::vector<int> ids(n);
    count = 0;
    for (size_t i = 0; i < n; ++i) {
        if (i > 0 && !keys[i].SamePosition(keys[i - 1]))
            ++count;
        ids[keys[i].vertex] = count;
    }
    if (n) ++count;
    return ids;
}

int FindWeightBone(const Source& src, const std::string& name) {
    for (int i = 0; i < src.numbones; ++i)
        if (_stricmp(src.localBone[i].name.c_str(), name.c_str()) == 0) return i;
    return -1;
}

int FindWeightSlot(const SrcBoneWeight& weights, int bone) {
    for (int i = 0; i < weights.numbones; ++i)
        if (weights.bone[i] == bone) return i;
    return -1;
}

bool ValidBoneWeights(const Source& src, const SrcBoneWeight& weights) {
    if (weights.numbones <= 0 || weights.numbones > lim::kMaxSrcBoneWeights) return false;
    for (int i = 0; i < weights.numbones; ++i)
        if (weights.bone[i] < 0 || weights.bone[i] >= src.numbones ||
            !std::isfinite(weights.weight[i]) || weights.weight[i] < 0.0f)
            return false;
    return true;
}

enum class WeightEditResult { Applied, NoRecipient, Full };

WeightEditResult SetBoneWeight(SrcBoneWeight& weights, int bone, float value) {
    if (value == 1.0f) {
        weights.numbones = 1;
        weights.bone[0] = bone;
        weights.weight[0] = 1.0f;
        return WeightEditResult::Applied;
    }

    const int slot = FindWeightSlot(weights, bone);
    if (slot < 0 && value == 0.0f) return WeightEditResult::Applied;

    double otherWeight = 0.0;
    int otherCount = 0;
    for (int i = 0; i < weights.numbones; ++i) {
        if (i == slot || weights.weight[i] <= 0.0f) continue;
        otherWeight += weights.weight[i];
        ++otherCount;
    }
    if (otherWeight == 0.0) return WeightEditResult::NoRecipient;
    if (value > 0.0f && otherCount >= lim::kMaxSrcBoneWeights) return WeightEditResult::Full;

    SrcBoneWeight updated;
    for (int i = 0; i < weights.numbones; ++i) {
        const float weight = i == slot ? value :
            static_cast<float>(weights.weight[i] * ((1.0 - value) / otherWeight));
        if (weight <= 0.0f) continue;
        const int next = updated.numbones++;
        updated.bone[next] = weights.bone[i];
        updated.weight[next] = weight;
    }
    if (slot < 0 && value > 0.0f) {
        const int next = updated.numbones++;
        updated.bone[next] = bone;
        updated.weight[next] = value;
    }
    weights = updated;
    return WeightEditResult::Applied;
}

WeightEditResult TransferBoneWeight(SrcBoneWeight& weights, int slot, int residual, float moved) {
    const float kept = weights.weight[slot] - moved;
    if (residual < 0) return SetBoneWeight(weights, weights.bone[slot], kept);

    const int residualSlot = FindWeightSlot(weights, residual);
    int count = 0;
    for (int i = 0; i < weights.numbones; ++i)
        if (weights.weight[i] > 0.0f) ++count;
    if (residualSlot < 0 && kept > 0.0f && count >= lim::kMaxSrcBoneWeights)
        return WeightEditResult::Full;

    SrcBoneWeight updated;
    for (int i = 0; i < weights.numbones; ++i) {
        float weight = i == slot ? kept : weights.weight[i];
        if (i == residualSlot) weight += moved;
        if (weight <= 0.0f) continue;
        const int next = updated.numbones++;
        updated.bone[next] = weights.bone[i];
        updated.weight[next] = weight;
    }
    if (residualSlot < 0) {
        const int next = updated.numbones++;
        updated.bone[next] = residual;
        updated.weight[next] = moved;
    }
    weights = updated;
    return WeightEditResult::Applied;
}

bool ContainsNoCase(std::string hay, std::string needle) {
    std::transform(hay.begin(), hay.end(), hay.begin(), ::tolower);
    std::transform(needle.begin(), needle.end(), needle.begin(), ::tolower);
    return hay.find(needle) != std::string::npos;
}

bool MaterialMatches(const std::string& material, const std::vector<std::string>& names,
                     bool contains = false) {
    const std::string base = std::filesystem::path(material).stem().string();
    for (const auto& name : names) {
        if (contains) {
            if (ContainsNoCase(material, name)) return true;
        } else if (_stricmp(name.c_str(), material.c_str()) == 0 || _stricmp(name.c_str(), base.c_str()) == 0) {
            return true;
        }
    }
    return false;
}

bool WeldAttributesMatch(const SrcVertex& a, const SrcVertex& b) {
    if (a.material != b.material || a.boneweight.numbones != b.boneweight.numbones)
        return false;
    for (int i = 0; i < a.boneweight.numbones; ++i) {
        if (a.boneweight.bone[i] != b.boneweight.bone[i] ||
            std::memcmp(&a.boneweight.weight[i], &b.boneweight.weight[i], sizeof(float)) != 0)
            return false;
    }
    return true;
}

bool DistanceWeldTargets(Source& src, const std::vector<char>& selection,
                         float distance, bool sharpEdges,
                         std::vector<int>& targets) {
    std::vector<int> order;
    for (size_t i = 0; i < src.vertex.size(); ++i)
        if (selection[i]) order.push_back(static_cast<int>(i));

    std::vector<Vector3> positions;
    positions.reserve(src.vertex.size());
    for (const auto& vertex : src.vertex) positions.push_back(vertex.position);
    auto coordinate = [&](int index, int axis) {
        const auto& p = positions[index];
        return axis == 0 ? p.x : axis == 1 ? p.y : p.z;
    };
    auto build = [&](auto&& self, int begin, int end, int axis) -> void {
        if (begin >= end) return;
        const int middle = begin + (end - begin) / 2;
        std::nth_element(order.begin() + begin, order.begin() + middle, order.begin() + end,
                         [&](int a, int b) {
                             const float ca = coordinate(a, axis), cb = coordinate(b, axis);
                             return ca < cb || (ca == cb && a < b);
                         });
        self(self, begin, middle, (axis + 1) % 3);
        self(self, middle + 1, end, (axis + 1) % 3);
    };
    build(build, 0, static_cast<int>(order.size()), 0);

    const float radiusSquared = distance * distance;
    auto squaredDistance = [](const Vector3& a, const Vector3& b) {
        const float x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
        return x * x + y * y + z * z;
    };
    targets.assign(src.vertex.size(), -1);
    std::vector<int> cluster, normalHeads;
    bool changed = false;
    for (size_t seed = 0; seed < src.vertex.size(); ++seed) {
        if (!selection[seed] || targets[seed] >= 0) continue;
        cluster.clear();
        auto gather = [&](auto&& self, int begin, int end, int axis) -> void {
            if (begin >= end) return;
            const int middle = begin + (end - begin) / 2, candidate = order[middle];
            const float delta = coordinate(static_cast<int>(seed), axis) - coordinate(candidate, axis);
            if (candidate != static_cast<int>(seed) && targets[candidate] < 0 &&
                WeldAttributesMatch(src.vertex[seed], src.vertex[candidate]) &&
                squaredDistance(positions[seed], positions[candidate]) <= radiusSquared)
                cluster.push_back(candidate);
            if (delta <= 0.0f || delta * delta <= radiusSquared)
                self(self, begin, middle, (axis + 1) % 3);
            if (delta >= 0.0f || delta * delta <= radiusSquared)
                self(self, middle + 1, end, (axis + 1) % 3);
        };
        gather(gather, 0, static_cast<int>(order.size()), 0);
        if (cluster.empty()) {
            targets[seed] = static_cast<int>(seed);
            continue;
        }
        changed = true;
        std::sort(cluster.begin(), cluster.end());
        cluster.push_back(static_cast<int>(seed));

        Vector3 center{};
        for (int index : cluster) {
            center.x += positions[index].x;
            center.y += positions[index].y;
            center.z += positions[index].z;
        }
        const float count = static_cast<float>(cluster.size());
        center = {center.x / count, center.y / count, center.z / count};
        int survivor = static_cast<int>(seed);
        for (int index : cluster) {
            const float candidateDistance = squaredDistance(center, positions[index]);
            const float bestDistance = squaredDistance(center, positions[survivor]);
            if (candidateDistance < bestDistance || (candidateDistance == bestDistance && index < survivor))
                survivor = index;
        }
        if (cluster.size() == 2) survivor = std::min(cluster[0], cluster[1]);

        normalHeads.clear();
        normalHeads.push_back(survivor);
        for (int index : cluster) {
            int head = survivor;
            if (sharpEdges) {
                head = -1;
                for (int normalHead : normalHeads) {
                    const auto& a = src.vertex[index].normal;
                    const auto& b = src.vertex[normalHead].normal;
                    if (a.x == b.x && a.y == b.y && a.z == b.z) {
                        head = normalHead;
                        break;
                    }
                }
                if (head < 0) {
                    head = index;
                    normalHeads.push_back(head);
                }
            }
            targets[index] = head;
            src.vertex[index].position = center;
        }
    }
    for (size_t i = 0; i < targets.size(); ++i)
        if (targets[i] < 0) targets[i] = static_cast<int>(i);
    return changed;
}

// One face in model-absolute vertex indices, before FillMeshes groups it.
struct MFace {
    int material;
    uint32_t a, b, c;
    uint16_t tag = 0;
};

// PointMeshesToVertexAndFaceData / BuildFaceList, same shape as the loader's.
// Vertices and faces must already be material-sorted.
void FillMeshes(Source& out, const std::vector<MFace>& faces) {
    const int numverts = static_cast<int>(out.vertex.size());
    const int numfaces = static_cast<int>(faces.size());
    out.mesh.assign(lim::kMaxSkins, SrcMesh{});
    out.meshindex.assign(lim::kMaxSkins, 0);
    for (int m = 0; m < lim::kMaxSkins; ++m) {
        out.mesh[m].vertexoffset = numverts;
        out.mesh[m].faceoffset = numfaces;
    }
    for (int i = 0; i < numverts; ++i) {
        const int m = out.vertex[i].material;
        out.mesh[m].numvertices++;
        if (out.mesh[m].vertexoffset > i)
            out.mesh[m].vertexoffset = i;
    }
    for (int i = 0; i < numfaces; ++i) {
        const int m = faces[i].material;
        out.mesh[m].numfaces++;
        if (out.mesh[m].faceoffset > i)
            out.mesh[m].faceoffset = i;
    }
    out.face.resize(numfaces);
    const bool tagged = std::any_of(faces.begin(), faces.end(), [](const MFace& f) { return f.tag != 0; });
    out.faceTag.assign(tagged ? numfaces : 0, 0);
    out.nummeshes = 0;
    for (int m = 0; m < lim::kMaxSkins; ++m) {
        if (!out.mesh[m].numfaces)
            continue;
        out.meshindex[out.nummeshes++] = m;
        const int base = out.mesh[m].vertexoffset;
        for (int i = out.mesh[m].faceoffset; i < out.mesh[m].faceoffset + out.mesh[m].numfaces;
             ++i) {
            out.face[i].a = faces[i].a - base;
            out.face[i].b = faces[i].b - base;
            out.face[i].c = faces[i].c - base;
            if (tagged)
                out.faceTag[i] = faces[i].tag;
        }
    }
}

void InflationVectors(const Source& src, float thickness, float thicknessClamp,
                      const std::vector<char>& selection, std::vector<Vector3>& push,
                      std::vector<float>& clampScale) {
    const int n = static_cast<int>(src.vertex.size());

    // Push along Blender solidify's high quality normal, built from face geometry
    // per position so authored normals cannot bend the hull: each edge takes the
    // sum of its (at most two) face normals, each position the sum of its edges.
    int numPositions = 0;
    const std::vector<int> posId = PositionIds(src, numPositions);
    struct EdgeFace {
        uint64_t ends;
        Vector3 normal;
    };
    std::vector<EdgeFace> edgeFaces;
    for (int mi = 0; mi < src.nummeshes; ++mi) {
        const SrcMesh& mesh = src.mesh[src.meshindex[mi]];
        for (int f = mesh.faceoffset; f < mesh.faceoffset + mesh.numfaces; ++f) {
            const uint32_t c[3] = {mesh.vertexoffset + src.face[f].a, mesh.vertexoffset + src.face[f].b,
                                   mesh.vertexoffset + src.face[f].c};
            if (!selection[c[0]] && !selection[c[1]] && !selection[c[2]])
                continue;
            const Vector3 &p0 = src.vertex[c[0]].position, &p1 = src.vertex[c[1]].position,
                          &p2 = src.vertex[c[2]].position;
            const Vector3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z}, e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
            // e2 x e1: faces are stored in stock studiomdl's (v1, v3, v2) winding
            Vector3 fn{e2.y * e1.z - e2.z * e1.y, e2.z * e1.x - e2.x * e1.z, e2.x * e1.y - e2.y * e1.x};
            if (pm::VectorNormalize(fn) <= 0.0f)
                continue;
            for (int k = 0; k < 3; ++k) {
                uint32_t a = static_cast<uint32_t>(posId[c[k]]);
                uint32_t b = static_cast<uint32_t>(posId[c[(k + 1) % 3]]);
                if (a == b)
                    continue;
                if (b < a)
                    std::swap(a, b);
                edgeFaces.push_back({(static_cast<uint64_t>(a) << 32) | b, fn});
            }
        }
    }
    // Stable: an edge sums its faces in face order, positions sum edges in edge
    // order - the float results depend on both.
    std::stable_sort(edgeFaces.begin(), edgeFaces.end(),
                     [](const EdgeFace& x, const EdgeFace& y) { return x.ends < y.ends; });
    std::vector<Vector3> byPos(numPositions, Vector3{0.0f, 0.0f, 0.0f});
    for (size_t i = 0; i < edgeFaces.size();) {
        const uint64_t ends = edgeFaces[i].ends;
        Vector3 sum{0.0f, 0.0f, 0.0f};
        int count = 0;
        for (; i < edgeFaces.size() && edgeFaces[i].ends == ends; ++i, ++count) {
            const Vector3& fn = edgeFaces[i].normal;
            sum = {sum.x + fn.x, sum.y + fn.y, sum.z + fn.z};
        }
        if (count > 2 || pm::VectorNormalize(sum) <= 0.0f)
            continue; // non-manifold edges add nothing
        for (uint64_t p : {ends >> 32, ends & 0xffffffffu}) {
            Vector3& s = byPos[p];
            s = {s.x + sum.x, s.y + sum.y, s.z + sum.z};
        }
    }
    push.assign(n, Vector3{});
    for (int i = 0; i < n; ++i) {
        Vector3 s = byPos[posId[i]];
        if (pm::VectorNormalize(s) <= 0.0f) {
            s = src.vertex[i].normal;
            pm::VectorNormalize(s);
        }
        push[i] = s;
    }

    // thicknessclamp: Blender solidify's Clamp. A vertex whose shortest edge is
    // under |thickness| * clamp scales by edge / that. Edges are measured
    // between positions, not split verts.
    clampScale.assign(n, 1.0f);
    const float clampOffset = std::fabs(thickness) * thicknessClamp;
    if (clampOffset > FLT_EPSILON) {
        std::vector<float> lenSq(numPositions, FLT_MAX);
        std::vector<char> hasEdge(numPositions, 0);
        for (int mi = 0; mi < src.nummeshes; ++mi) {
            const SrcMesh& mesh = src.mesh[src.meshindex[mi]];
            for (int f = mesh.faceoffset; f < mesh.faceoffset + mesh.numfaces; ++f) {
                const uint32_t c[3] = {mesh.vertexoffset + src.face[f].a, mesh.vertexoffset + src.face[f].b,
                                  mesh.vertexoffset + src.face[f].c};
                if (!selection[c[0]] && !selection[c[1]] && !selection[c[2]])
                    continue;
                for (int k = 0; k < 3; ++k) {
                    const Vector3 &a = src.vertex[c[k]].position, &b = src.vertex[c[(k + 1) % 3]].position;
                    const float l = (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z);
                    if (l == 0.0f)
                        continue;
                    for (uint32_t v : {c[k], c[(k + 1) % 3]}) {
                        const int p = posId[v];
                        lenSq[p] = std::min(lenSq[p], l);
                        hasEdge[p] = 1;
                    }
                }
            }
        }
        for (int i = 0; i < n; ++i) {
            const int p = posId[i];
            if (hasEdge[p] && lenSq[p] < clampOffset * clampOffset)
                clampScale[i] = std::sqrt(lenSq[p]) / clampOffset;
        }
    }
}

void ApplyInflation(Source& src, const std::vector<char>& selection,
                    const std::vector<Vector3>& push, const std::vector<float>& distance,
                    bool hull = false) {
    for (SrcMorphAnim& morph : src.morphs) {
        for (SrcVertAnim& va : morph.vanims) {
            if (va.vertex < 0 || static_cast<size_t>(va.vertex) >= src.vertex.size() ||
                !selection[va.vertex]) continue;
            const Vector3& base = push[va.vertex];
            const Vector3& normal = hull ? base : src.vertex[va.vertex].normal;
            Vector3 target{normal.x + va.normal.x, normal.y + va.normal.y, normal.z + va.normal.z};
            pm::VectorNormalize(target);
            va.pos.x += distance[va.vertex] * (target.x - base.x);
            va.pos.y += distance[va.vertex] * (target.y - base.y);
            va.pos.z += distance[va.vertex] * (target.z - base.z);
        }
    }

    for (size_t i = 0; i < src.vertex.size(); ++i) {
        if (!selection[i]) continue;
        Vector3& position = src.vertex[i].position;
        position.x += distance[i] * push[i].x;
        position.y += distance[i] * push[i].y;
        position.z += distance[i] * push[i].z;
    }
}

const Source::EditStream* FindEditStream(const Source& src, const std::string& name,
                                         EditStreamKind kind, int component) {
    for (const auto& stream : src.editStreams)
        if (stream.kind == kind && stream.component == component &&
            _stricmp(stream.name.c_str(), name.c_str()) == 0)
            return &stream;
    return nullptr;
}

// CalcModelTangentSpaces's basis, returned instead of stored on the source. Per vertex tangent
// and handedness; w = 0 when the UVs give no tangent.
std::vector<Vector4> ComputeTangents(const Source& src) {
    auto cross = [](const Vector3& a, const Vector3& b) {
        return Vector3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    };

    std::vector<Vector3> sSum(src.vertex.size()), tSum(src.vertex.size());
    for (int mi = 0; mi < src.nummeshes; ++mi) {
        const SrcMesh& mesh = src.mesh[src.meshindex[mi]];
        for (int f = mesh.faceoffset; f < mesh.faceoffset + mesh.numfaces; ++f) {
            const uint32_t corners[3] = {mesh.vertexoffset + src.face[f].a, mesh.vertexoffset + src.face[f].b,
                                         mesh.vertexoffset + src.face[f].c};
            const SrcVertex &v0 = src.vertex[corners[0]], &v1 = src.vertex[corners[1]], &v2 = src.vertex[corners[2]];

            Vector3 s, t;
            CalcTriangleTangentSpace(v0.position, v1.position, v2.position,
                                     v0.texcoord, v1.texcoord, v2.texcoord, s, t);
            for (uint32_t corner : corners) {
                sSum[corner] = {sSum[corner].x + s.x, sSum[corner].y + s.y, sSum[corner].z + s.z};
                tSum[corner] = {tSum[corner].x + t.x, tSum[corner].y + t.y, tSum[corner].z + t.z};
            }
        }
    }

    std::vector<Vector4> tangents(src.vertex.size());
    for (size_t i = 0; i < tangents.size(); ++i) {
        const Vector3& n = src.vertex[i].normal;
        const Vector3 handed = cross(sSum[i], tSum[i]);
        const float w = handed.x * n.x + handed.y * n.y + handed.z * n.z < 0.0f ? -1.0f : 1.0f;

        // S made perpendicular to N
        Vector3 tangent = cross(cross(n, sSum[i]), n);
        if (pm::VectorNormalize(tangent) > 0.0f)
            tangents[i] = {tangent.x, tangent.y, tangent.z, w};
    }
    return tangents;
}

// Names the source meshes of selected vertices where any of the streams has no value.
std::string MissingStreamError(const Source& src, const std::vector<char>& selection,
                               std::initializer_list<const Source::EditStream*> streams, const std::string& label) {
    std::vector<char> named(src.editMeshes.size(), 0);
    std::string meshes;
    for (size_t i = 0; i < selection.size(); ++i) {
        if (!selection[i] || i >= src.vertexEditMesh.size()) continue;
        if (std::all_of(streams.begin(), streams.end(),
                        [i](const Source::EditStream* s) { return std::isfinite(s->values[i]); }))
            continue;

        const int mesh = src.vertexEditMesh[i];
        if (named[mesh]) continue;
        named[mesh] = 1;
        const auto& info = src.editMeshes[mesh];
        meshes += (meshes.empty() ? "\"" : ", \"") + (info.name.empty() ? info.dagName : info.name) + "\"";
    }

    std::string error = "selected vertices have no " + label;
    if (!meshes.empty()) error += " (meshes without it: " + meshes + ")";
    return error;
}

// Decode a tangent-frame 0..1 RGB stream into a per-vertex push direction.
bool StreamDirections(const Source& src, const EditMeshOperation& op, const std::vector<char>& selection,
                      std::vector<Vector3>& push, std::string& error) {
    const Source::EditStream* channel[3];
    for (int k = 0; k < 3; ++k) {
        channel[k] = FindEditStream(src, op.directionStream, EditStreamKind::Channel, k);
        if (!channel[k]) {
            error = "no kept mesh has vector stream \"" + op.directionStream + "\"";
            return false;
        }
    }

    // 8-bit (0.5, 0.5, 0.5) decodes to length ~0.007 and still means no direction
    const float kMinLength = 0.01f;
    const std::vector<Vector4> tangents = ComputeTangents(src);
    size_t fallbacks = 0;
    push.assign(src.vertex.size(), Vector3{});
    for (size_t i = 0; i < push.size(); ++i) {
        if (!selection[i]) continue;

        const float r = channel[0]->values[i], g = channel[1]->values[i], b = channel[2]->values[i];
        if (!std::isfinite(r) || !std::isfinite(g) || !std::isfinite(b)) {
            error = MissingStreamError(src, selection, {channel[0], channel[1], channel[2]},
                                       "vector stream \"" + op.directionStream + "\"");
            return false;
        }

        Vector3 n = src.vertex[i].normal;
        pm::VectorNormalize(n);
        const Vector4& t = tangents[i];
        const Vector3 d{r * 2.0f - 1.0f, (g * 2.0f - 1.0f) * (op.flipY ? -1.0f : 1.0f), b * 2.0f - 1.0f};
        const Vector3 bitangent{(n.y * t.z - n.z * t.y) * t.w, (n.z * t.x - n.x * t.z) * t.w,
                                (n.x * t.y - n.y * t.x) * t.w};

        Vector3 direction{t.x * d.x + bitangent.x * d.y + n.x * d.z,
                          t.y * d.x + bitangent.y * d.y + n.y * d.z,
                          t.z * d.x + bitangent.z * d.y + n.z * d.z};
        const float encoded = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
        if (t.w == 0.0f || encoded < kMinLength || pm::VectorNormalize(direction) <= 0.0f) {
            direction = n;
            ++fallbacks;
        }
        push[i] = direction;
    }

    if (fallbacks) {
        std::printf("$meshedit: $inflate directionstream \"%s\": %zu vertices have no usable "
                    "direction or tangent and use the vertex normal\n",
                    op.directionStream.c_str(), fallbacks);
    }

    if (op.closeSeams) {
        int numPositions = 0;
        const std::vector<int> posId = PositionIds(src, numPositions);
        std::vector<Vector3> sums(numPositions, Vector3{0.0f, 0.0f, 0.0f});

        for (size_t i = 0; i < push.size(); ++i) {
            if (!selection[i]) continue;
            Vector3& sum = sums[posId[i]];
            sum = {sum.x + push[i].x, sum.y + push[i].y, sum.z + push[i].z};
        }
        for (size_t i = 0; i < push.size(); ++i) {
            if (!selection[i]) continue;
            Vector3 average = sums[posId[i]];
            if (pm::VectorNormalize(average) > 0.0f) push[i] = average;
        }
    }
    return true;
}

void ReindexEditVertices(Source& src, const std::vector<int>& origins, std::vector<char>& selection) {
    std::vector<int> head(src.vertex.size(), -1), next(origins.size(), -1);
    std::vector<SrcVertex> vertices;
    std::vector<char> picked;
    vertices.reserve(origins.size());
    picked.reserve(origins.size());
    for (int v : origins) {
        vertices.push_back(src.vertex[v]);
        picked.push_back(selection[v]);
    }
    for (size_t i = origins.size(); i-- > 0;) {
        next[i] = head[origins[i]];
        head[origins[i]] = static_cast<int>(i);
    }

    if (!src.vertexEditMesh.empty()) {
        std::vector<int> meshes;
        meshes.reserve(origins.size());
        for (int v : origins) meshes.push_back(src.vertexEditMesh[v]);
        std::vector<std::pair<int, int>> extras;
        for (const auto& [vertex, mesh] : src.extraEditMeshes)
            for (int v = head[vertex]; v >= 0; v = next[v]) extras.emplace_back(v, mesh);
        src.vertexEditMesh.swap(meshes);
        src.extraEditMeshes.swap(extras);
    }
    if (!src.vertexPart.empty()) {
        std::vector<int> parts;
        parts.reserve(origins.size());
        for (int v : origins) parts.push_back(src.vertexPart[v]);
        src.vertexPart.swap(parts);
    }

    for (auto& stream : src.editStreams) {
        std::vector<float> values;
        values.reserve(origins.size());
        for (int v : origins) values.push_back(stream.values[v]);
        stream.values.swap(values);
    }
    for (auto& morph : src.morphs) {
        std::vector<SrcVertAnim> deltas;
        deltas.reserve(morph.vanims.size());
        for (const auto& va : morph.vanims) {
            if (va.vertex < 0 || static_cast<size_t>(va.vertex) >= head.size()) continue;
            for (int v = head[va.vertex]; v >= 0; v = next[v]) {
                SrcVertAnim copy = va;
                copy.vertex = v;
                deltas.push_back(copy);
            }
        }
        morph.vanims.swap(deltas);
    }
    src.vertex.swap(vertices);
    selection.swap(picked);
}

std::vector<MFace> AbsoluteFaces(const Source& src) {
    std::vector<MFace> faces;
    faces.reserve(src.face.size());
    for (int mi = 0; mi < src.nummeshes; ++mi) {
        const int material = src.meshindex[mi];
        const auto& mesh = src.mesh[material];
        for (int f = mesh.faceoffset; f < mesh.faceoffset + mesh.numfaces; ++f) {
            const auto& face = src.face[f];
            faces.push_back({material, mesh.vertexoffset + face.a, mesh.vertexoffset + face.b,
                             mesh.vertexoffset + face.c, src.faceTag.empty() ? uint16_t(0) : src.faceTag[f]});
        }
    }
    return faces;
}

// Stable counting sort of [0, n) by material; true when the order is already sorted.
template <class MaterialOf>
bool StableMaterialOrder(size_t n, MaterialOf material, std::vector<int>& order) {
    std::vector<int> start(lim::kMaxSkins + 1, 0);
    for (size_t i = 0; i < n; ++i) ++start[material(i) + 1];
    for (int m = 0; m < lim::kMaxSkins; ++m) start[m + 1] += start[m];
    order.resize(n);
    bool identity = true;
    for (size_t i = 0; i < n; ++i) {
        const int slot = start[material(i)]++;
        order[slot] = static_cast<int>(i);
        identity = identity && slot == static_cast<int>(i);
    }
    return identity;
}

// Returns the old index of each vertex in its new place, empty when no vertex moved.
std::vector<int> RebuildEditMeshes(Source& src, std::vector<MFace>& faces, std::vector<char>& selection) {
    std::vector<int> origins;
    const bool sortedVerts = StableMaterialOrder(
        src.vertex.size(), [&](size_t i) { return src.vertex[i].material; }, origins);
    if (sortedVerts) {
        // nothing moves; only the out-of-range deltas a reindex drops need dropping
        for (auto& morph : src.morphs)
            morph.vanims.erase(std::remove_if(morph.vanims.begin(), morph.vanims.end(), [&](const SrcVertAnim& va) {
                return va.vertex < 0 || static_cast<size_t>(va.vertex) >= src.vertex.size();
            }), morph.vanims.end());
    } else {
        std::vector<int> remap(src.vertex.size());
        for (size_t i = 0; i < origins.size(); ++i) remap[origins[i]] = static_cast<int>(i);
        ReindexEditVertices(src, origins, selection);
        for (auto& face : faces) {
            face.a = remap[face.a];
            face.b = remap[face.b];
            face.c = remap[face.c];
        }
    }
    std::vector<int> faceOrder;
    if (!StableMaterialOrder(faces.size(), [&](size_t i) { return faces[i].material; }, faceOrder)) {
        std::vector<MFace> sorted;
        sorted.reserve(faces.size());
        for (int f : faceOrder) sorted.push_back(faces[f]);
        faces.swap(sorted);
    }
    FillMeshes(src, faces);

    if (sortedVerts) origins.clear();
    return origins;
}

void PruneEditVertices(Source& src, std::vector<MFace>& faces, std::vector<char>& selection) {
    std::vector<int> remap(src.vertex.size(), -1), origins;
    for (const auto& face : faces) remap[face.a] = remap[face.b] = remap[face.c] = 0;
    for (size_t i = 0; i < remap.size(); ++i) {
        if (remap[i] < 0) continue;
        remap[i] = static_cast<int>(origins.size());
        origins.push_back(static_cast<int>(i));
    }
    for (auto& face : faces) {
        face.a = remap[face.a];
        face.b = remap[face.b];
        face.c = remap[face.c];
    }
    ReindexEditVertices(src, origins, selection);
}

} // namespace

std::vector<int> RemapMaterials(Source& src, const std::vector<int>& remap) {
    std::vector<MFace> faces = AbsoluteFaces(src);
    for (MFace& face : faces) face.material = remap[face.material];
    for (SrcVertex& vertex : src.vertex) vertex.material = remap[vertex.material];

    std::vector<char> selection(src.vertex.size(), 0);
    return RebuildEditMeshes(src, faces, selection);
}

void WeldVertices(Source& src, std::vector<char>& selection, float distance, bool sharpEdges) {
    const int n = static_cast<int>(src.vertex.size());
    if (n == 0)
        return;

    std::vector<int> rep;
    if (!DistanceWeldTargets(src, selection, distance, sharpEdges, rep))
        return;

    std::vector<int> remap(n, -1);
    std::vector<SrcVertex> kept;
    kept.reserve(n);
    std::vector<Vector3> normalSum;
    std::vector<int> survivors;
    for (int i = 0; i < n; ++i) {
        if (rep[i] == i) {
            remap[i] = static_cast<int>(kept.size());
            kept.push_back(src.vertex[i]);
            normalSum.push_back(src.vertex[i].normal);
            survivors.push_back(i);
        }
    }
    for (int i = 0; i < n; ++i) {
        remap[i] = remap[rep[i]];
        if (rep[i] != i) {
            Vector3& sum = normalSum[remap[i]];
            sum.x += src.vertex[i].normal.x;
            sum.y += src.vertex[i].normal.y;
            sum.z += src.vertex[i].normal.z;
        }
    }
    for (size_t i = 0; i < kept.size(); ++i) {
        if (sharpEdges || !selection[survivors[i]]) continue;
        Vector3 nrm = normalSum[i];
        if (pm::VectorNormalize(nrm) > 0.0f)
            kept[i].normal = nrm;
    }

    // faces are mesh-relative, so go through absolute indices; face order and
    // per-material face ranges are untouched, only the vertex ranges move
    std::vector<SrcFace> faces = src.face;
    for (int m = 0; m < static_cast<int>(src.mesh.size()); ++m) {
        const SrcMesh& mesh = src.mesh[m];
        for (int f = mesh.faceoffset; f < mesh.faceoffset + mesh.numfaces; ++f) {
            faces[f].a = static_cast<uint32_t>(remap[src.face[f].a + mesh.vertexoffset]);
            faces[f].b = static_cast<uint32_t>(remap[src.face[f].b + mesh.vertexoffset]);
            faces[f].c = static_cast<uint32_t>(remap[src.face[f].c + mesh.vertexoffset]);
        }
    }

    src.vertex.swap(kept);
    if (!src.vertexEditMesh.empty()) {
        std::vector<int> meshes;
        meshes.reserve(survivors.size());
        for (int v : survivors) meshes.push_back(src.vertexEditMesh[v]);

        std::vector<std::pair<int, int>> extras;
        for (int v = 0; v < n; ++v)
            if (src.vertexEditMesh[v] != meshes[remap[v]])
                extras.emplace_back(remap[v], src.vertexEditMesh[v]);
        for (const auto& [vertex, mesh] : src.extraEditMeshes)
            if (mesh != meshes[remap[vertex]]) extras.emplace_back(remap[vertex], mesh);
        std::sort(extras.begin(), extras.end());
        extras.erase(std::unique(extras.begin(), extras.end()), extras.end());
        src.vertexEditMesh.swap(meshes);
        src.extraEditMeshes.swap(extras);
    }
    for (auto& stream : src.editStreams) {
        std::vector<float> values;
        values.reserve(survivors.size());
        for (int v : survivors) values.push_back(stream.values[v]);
        stream.values.swap(values);
    }
    std::vector<char> keptSelection;
    keptSelection.reserve(survivors.size());
    for (int v : survivors) keptSelection.push_back(selection[v]);
    selection.swap(keptSelection);

    const int newCount = static_cast<int>(src.vertex.size());
    for (int m = 0; m < static_cast<int>(src.mesh.size()); ++m) {
        SrcMesh& mesh = src.mesh[m];
        if (!mesh.numvertices)
            continue;
        mesh.numvertices = 0;
        mesh.vertexoffset = newCount;
    }
    for (int i = 0; i < newCount; ++i) {
        SrcMesh& mesh = src.mesh[src.vertex[i].material];
        mesh.numvertices++;
        if (mesh.vertexoffset > i)
            mesh.vertexoffset = i;
    }
    for (int m = 0; m < static_cast<int>(src.mesh.size()); ++m) {
        const SrcMesh& mesh = src.mesh[m];
        for (int f = mesh.faceoffset; f < mesh.faceoffset + mesh.numfaces; ++f) {
            src.face[f].a = faces[f].a - mesh.vertexoffset;
            src.face[f].b = faces[f].b - mesh.vertexoffset;
            src.face[f].c = faces[f].c - mesh.vertexoffset;
        }
    }

    // a morph delta on a welded-away vertex lands on its survivor; the first
    // one wins, the rest would fight over the same vertex
    for (SrcMorphAnim& morph : src.morphs) {
        std::vector<char> seen(newCount, 0);
        std::vector<SrcVertAnim> out;
        out.reserve(morph.vanims.size());
        for (SrcVertAnim va : morph.vanims) {
            if (va.vertex < 0 || va.vertex >= n)
                continue;
            va.vertex = remap[va.vertex];
            if (seen[va.vertex])
                continue;
            seen[va.vertex] = 1;
            out.push_back(va);
        }
        morph.vanims.swap(out);
    }

    auto weldedFaces = AbsoluteFaces(src);
    std::set<std::tuple<int, uint32_t, uint32_t, uint32_t>> seenFaces;
    auto samePosition = [&](uint32_t a, uint32_t b) {
        const auto& p = src.vertex[a].position;
        const auto& q = src.vertex[b].position;
        return p.x == q.x && p.y == q.y && p.z == q.z;
    };
    weldedFaces.erase(std::remove_if(weldedFaces.begin(), weldedFaces.end(), [&](const MFace& face) {
        if (!selection[face.a] && !selection[face.b] && !selection[face.c])
            return false;
        if (samePosition(face.a, face.b) || samePosition(face.b, face.c) || samePosition(face.c, face.a))
            return true;
        uint32_t corners[] = {face.a, face.b, face.c};
        std::sort(corners, corners + 3);
        return !seenFaces.emplace(face.material, corners[0], corners[1], corners[2]).second;
    }), weldedFaces.end());

    PruneEditVertices(src, weldedFaces, selection);
    FillMeshes(src, weldedFaces);
}

void FlipNormals(Source& src) {
    for (SrcVertex& v : src.vertex) {
        v.normal = {-v.normal.x, -v.normal.y, -v.normal.z};
        v.tangentS.w = -v.tangentS.w;
    }
    for (SrcMorphAnim& morph : src.morphs)
        for (SrcVertAnim& va : morph.vanims)
            va.normal = {-va.normal.x, -va.normal.y, -va.normal.z};
    for (SrcFace& face : src.face)
        std::swap(face.b, face.c);
}

void PlaceSource(Source& src, const Vector3& origin, const Vector3& anglesDeg) {
    const auto isZero = [](const Vector3& v) { return v.x == 0.0f && v.y == 0.0f && v.z == 0.0f; };
    if (isZero(origin) && isZero(anglesDeg))
        return;

    pm::matrix3x4 place;
    pm::AngleMatrixDeg(anglesDeg, place);
    place.m[0][3] = origin.x;
    place.m[1][3] = origin.y;
    place.m[2][3] = origin.z;

    for (SrcVertex& v : src.vertex) {
        const Vector3 tangent = pm::VectorRotate({v.tangentS.x, v.tangentS.y, v.tangentS.z}, place);
        v.position = pm::VectorTransform(v.position, place);
        v.normal = pm::VectorRotate(v.normal, place);
        v.tangentS = {tangent.x, tangent.y, tangent.z, v.tangentS.w};
    }
    for (SrcMorphAnim& morph : src.morphs) {
        for (SrcVertAnim& va : morph.vanims) {
            va.pos = pm::VectorRotate(va.pos, place);
            va.normal = pm::VectorRotate(va.normal, place);
        }
    }

    // The other bones are relative to a root, so they follow it.
    for (SourceAnim& anim : src.anims) {
        for (std::vector<SrcBonePose>& frame : anim.frames) {
            for (size_t i = 0; i < frame.size() && i < src.localBone.size(); ++i) {
                if (src.localBone[i].parent >= 0)
                    continue;

                pm::matrix3x4 root;
                pm::AngleMatrix(frame[i].rot, frame[i].pos, root);
                pm::MatrixAngles(pm::ConcatTransforms(place, root), frame[i].rot, frame[i].pos);
            }
        }
    }
    for (matrix3x4& bind : src.boneToPose)
        bind = pm::ConcatTransforms(place, bind);
}

const char* CheckSelectionVolume(const SelectionVolume& volume, bool sphere) {
    const auto finite = [](const Vector3& v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    if (!finite(volume.center)) return "the center must be finite";
    if (sphere)
        return std::isfinite(volume.radius) && volume.radius >= 0.0f ? nullptr
                                                                     : "the radius must be zero or more";
    if (!finite(volume.angles)) return "the angles must be finite";
    if (!finite(volume.size) || volume.size.x < 0.0f || volume.size.y < 0.0f || volume.size.z < 0.0f)
        return "every size axis must be zero or more";
    return nullptr;
}

bool InsideSelectionVolume(const SelectionVolume& volume, bool sphere, const Vector3& point) {
    const Vector3 offset{point.x - volume.center.x, point.y - volume.center.y, point.z - volume.center.z};
    if (sphere)
        return offset.x * offset.x + offset.y * offset.y + offset.z * offset.z <= volume.radius * volume.radius;

    matrix3x4 rotation;
    pm::AngleMatrixDeg(volume.angles, rotation);
    const Vector3 local = pm::VectorIRotate(offset, rotation);
    return std::fabs(local.x) <= volume.size.x * 0.5f && std::fabs(local.y) <= volume.size.y * 0.5f &&
           std::fabs(local.z) <= volume.size.z * 0.5f;
}

const char* CheckSelectionRay(const SelectionRay& ray) {
    const auto finite = [](const Vector3& v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    if (!finite(ray.origin) || !finite(ray.direction)) return "the ray must be finite";
    return nullptr;
}

bool HasSelectionRay(const SelectionRay& ray) {
    if (CheckSelectionRay(ray)) return false;
    const float lengthSq = ray.direction.x * ray.direction.x +
                           ray.direction.y * ray.direction.y +
                           ray.direction.z * ray.direction.z;
    return lengthSq > 1e-12f;
}

static Vector3 Scaled(const Vector3& v, float scale) {
    return {v.x * scale, v.y * scale, v.z * scale};
}

void ScaleVolume(SelectionVolume& volume, float scale) {
    volume.center = Scaled(volume.center, scale);
    volume.size = Scaled(volume.size, std::fabs(scale));
    volume.radius *= std::fabs(scale);
}

void ScaleEdit(EditMeshOperation& op, float scale) {
    switch (op.kind) {
    case MeshOperation::SelectBox:
    case MeshOperation::SelectSphere:
        ScaleVolume(op.volume, scale);
        break;
    case MeshOperation::SelectFaces:
        op.ray.origin = Scaled(op.ray.origin, scale);
        if (scale < 0.0f) op.ray.direction = Scaled(op.ray.direction, -1.0f);
        break;
    case MeshOperation::ShiftWeights:
        op.offset = Scaled(op.offset, scale);
        break;
    case MeshOperation::Weld:
    case MeshOperation::Inflate:
        op.value *= std::fabs(scale);
        break;
    default:
        break;
    }
}

static bool CastSelectionRay(const Source& src, const SelectionRay& ray, const std::vector<MFace>& faces,
                             int& hitFace, float& hitDistance) {
    const double dx = ray.direction.x, dy = ray.direction.y, dz = ray.direction.z;
    const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!(len > 1e-12)) return false;

    const double ux = dx / len, uy = dy / len, uz = dz / len;
    const double ox = ray.origin.x, oy = ray.origin.y, oz = ray.origin.z;

    bool found = false;
    bool bestFront = false;
    double bestT = std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < faces.size(); ++i) {
        const auto& face = faces[i];
        const Vector3& pa = src.vertex[face.a].position;
        const Vector3& pb = src.vertex[face.b].position;
        const Vector3& pc = src.vertex[face.c].position;

        const double abx = double(pb.x) - pa.x, aby = double(pb.y) - pa.y, abz = double(pb.z) - pa.z;
        const double acx = double(pc.x) - pa.x, acy = double(pc.y) - pa.y, acz = double(pc.z) - pa.z;

        const double px = uy * acz - uz * acy;
        const double py = uz * acx - ux * acz;
        const double pz = ux * acy - uy * acx;
        const double det = abx * px + aby * py + abz * pz;
        if (std::fabs(det) < 1e-12) continue;

        const double invDet = 1.0 / det;
        const double tx = ox - pa.x, ty = oy - pa.y, tz = oz - pa.z;
        const double u = (tx * px + ty * py + tz * pz) * invDet;
        if (u < 0.0 || u > 1.0) continue;

        const double qx = ty * abz - tz * aby;
        const double qy = tz * abx - tx * abz;
        const double qz = tx * aby - ty * abx;
        const double v = (ux * qx + uy * qy + uz * qz) * invDet;
        if (v < 0.0 || u + v > 1.0) continue;

        const double t = (acx * qx + acy * qy + acz * qz) * invDet;
        if (t < 0.0) continue;

        // Faces use CW (v1, v3, v2) winding: det < 0 faces the incoming ray.
        const bool front = det < 0.0;
        const bool closer = t + 1e-5 < bestT;
        const bool tieFront = std::fabs(t - bestT) <= 1e-5 && front && !bestFront;
        if (found && !closer && !tieFront) continue;

        found = true;
        bestT = t;
        bestFront = front;
        hitFace = static_cast<int>(i);
    }

    if (!found) return false;
    hitDistance = static_cast<float>(bestT);
    return true;
}

// Floods across shared geometric edges (ignoring UV/normal/material splits), matching Blender's BMW_ISLAND.
static void SelectLinkedFaces(const Source& src, const std::vector<MFace>& faces, int seedFace,
                              std::vector<char>& matches) {
    if (seedFace < 0 || static_cast<size_t>(seedFace) >= faces.size()) return;

    int numPositions = 0;
    const std::vector<int> posId = PositionIds(src, numPositions);

    struct EdgeUse {
        uint64_t key;
        int face;
        int slot;
    };
    std::vector<EdgeUse> uses;
    uses.reserve(faces.size() * 3);
    for (size_t f = 0; f < faces.size(); ++f) {
        const uint32_t corners[3] = {faces[f].a, faces[f].b, faces[f].c};
        for (int k = 0; k < 3; ++k) {
            uint32_t a = static_cast<uint32_t>(posId[corners[k]]);
            uint32_t b = static_cast<uint32_t>(posId[corners[(k + 1) % 3]]);
            if (a == b) continue;
            if (b < a) std::swap(a, b);
            uses.push_back({(static_cast<uint64_t>(a) << 32) | b, static_cast<int>(f), k});
        }
    }

    std::sort(uses.begin(), uses.end(), [](const EdgeUse& x, const EdgeUse& y) { return x.key < y.key; });

    std::vector<int> faceEdges(faces.size() * 3, -1);
    std::vector<int> edgeStart;
    std::vector<int> edgeFaces;
    edgeFaces.reserve(uses.size());
    for (size_t i = 0; i < uses.size();) {
        const int edgeId = static_cast<int>(edgeStart.size());
        edgeStart.push_back(static_cast<int>(edgeFaces.size()));
        const uint64_t key = uses[i].key;
        for (; i < uses.size() && uses[i].key == key; ++i) {
            faceEdges[static_cast<size_t>(uses[i].face) * 3 + static_cast<size_t>(uses[i].slot)] = edgeId;
            edgeFaces.push_back(uses[i].face);
        }
    }
    edgeStart.push_back(static_cast<int>(edgeFaces.size()));

    std::vector<char> visited(faces.size(), 0);
    std::vector<int> queue;
    queue.push_back(seedFace);
    visited[static_cast<size_t>(seedFace)] = 1;

    for (size_t head = 0; head < queue.size(); ++head) {
        const int face = queue[head];
        const MFace& mf = faces[static_cast<size_t>(face)];
        matches[mf.a] = 1;
        matches[mf.b] = 1;
        matches[mf.c] = 1;

        for (int k = 0; k < 3; ++k) {
            const int edgeId = faceEdges[static_cast<size_t>(face) * 3 + static_cast<size_t>(k)];
            if (edgeId < 0) continue;

            for (int j = edgeStart[static_cast<size_t>(edgeId)]; j < edgeStart[static_cast<size_t>(edgeId) + 1]; ++j) {
                const int next = edgeFaces[static_cast<size_t>(j)];
                if (visited[static_cast<size_t>(next)]) continue;
                visited[static_cast<size_t>(next)] = 1;
                queue.push_back(next);
            }
        }
    }
}

static const char* OperationPerfName(MeshOperation kind) {
    static const char* const kNames[] = {
        "select stream", "select material", "select mesh", "select mesh by stream",
        "select weights", "set weight", "shift weights",
        "select all", "select none", "invert selection", "delete faces",
        "delete vertices", "duplicate", "replace material", "add material suffix", "flip normals", "weld",
        "inflate", "switch uv", "select box", "select sphere", "select faces"};
    static_assert(std::size(kNames) == static_cast<size_t>(MeshOperation::SelectFaces) + 1);
    const size_t i = static_cast<size_t>(kind);
    return i < std::size(kNames) ? kNames[i] : "other";
}

static const char* SelectorName(const EditMeshOperation& op) {
    switch (op.kind) {
    case MeshOperation::SelectStream: return "$selectdatastream";
    case MeshOperation::SelectMaterial: return op.contains ? "$selectmaterialsubstring" : "$selectmaterial";
    case MeshOperation::SelectMesh: return op.contains ? "$selectmeshsubstring" : "$selectmesh";
    case MeshOperation::SelectMeshByStream: return "$selectmeshbystream";
    case MeshOperation::SelectBox: return "select box";
    case MeshOperation::SelectSphere: return "select sphere";
    case MeshOperation::SelectFaces: return "select faces";
    case MeshOperation::SelectWeights: return "$selectweights";
    default: return nullptr;
    }
}

static bool HasStreamChannels(const Source& src, const std::string& name, int first, int last) {
    for (int channel = first; channel <= last; ++channel)
        if (!FindEditStream(src, name, EditStreamKind::Channel, channel)) return false;
    return true;
}

// A Meshes band edit step whose bone or stream this mesh lacks; it is skipped here.
static bool TargetMissing(const Source& src, const EditMeshOperation& op) {
    switch (op.kind) {
    case MeshOperation::SetWeight:
        return FindWeightBone(src, op.name) < 0;
    case MeshOperation::ShiftWeights:
        return FindWeightBone(src, op.name) < 0 ||
               (!op.residualBone.empty() && FindWeightBone(src, op.residualBone) < 0);
    case MeshOperation::SwitchUV:
        return !FindEditStream(src, op.name, EditStreamKind::UV, 0) ||
               !FindEditStream(src, op.name, EditStreamKind::UV, 1);
    case MeshOperation::Inflate:
        if (!op.directionStream.empty() && !HasStreamChannels(src, op.directionStream, 0, 2)) return true;
        if (op.weightStream.empty()) return false;
        return op.weightChannel < 0 ? !FindEditStream(src, op.weightStream, EditStreamKind::Float, -1)
                                    : !HasStreamChannels(src, op.weightStream, op.weightChannel, op.weightChannel);
    default:
        return false;
    }
}

std::string EditMeshMissWarning(const EditMeshOperation& op) {
    if (const char* selector = SelectorName(op)) return std::string("$meshedit: ") + selector + ": no vertices matched";

    switch (op.kind) {
    case MeshOperation::SetWeight:
        return "$meshedit: $setweight: no edited mesh has bone \"" + op.name + "\"";
    case MeshOperation::ShiftWeights:
        return "$meshedit: $shiftweights: no edited mesh has bone \"" + op.name + "\"" +
               (op.residualBone.empty() ? std::string() : " and \"" + op.residualBone + "\"");
    case MeshOperation::SwitchUV:
        return "$meshedit: switch uv: no edited mesh has UV stream \"" + op.name + "\"";
    case MeshOperation::Inflate:
        return op.directionStream.empty() && op.weightStream.empty()
            ? std::string() : "$meshedit: inflate: no edited mesh has the streams it names";
    default:
        return {};
    }
}

bool ApplyEditMesh(Source& src, MaterialTable& mats,
                   const std::vector<EditMeshOperation>& operations,
                   std::string* err, int* errorLine, std::vector<char>* reached, bool startNone) {
    std::vector<char> selection(src.vertex.size(), startNone ? 0 : 1);
    if (reached) reached->resize(operations.size());
    bool tangentsDirty = false;
    for (std::size_t step = 0; step < operations.size(); ++step) {
        const auto& op = operations[step];
        PULSE_PERF("meshedit", OperationPerfName(op.kind));
        auto fail = [&](const std::string& message) {
            if (err) *err = message;
            if (errorLine) *errorLine = op.line;
            return false;
        };
        if (reached) {
            if (TargetMissing(src, op)) continue;
            if (!SelectorName(op)) (*reached)[step] = 1;
        }
        if (op.kind == MeshOperation::SelectAll || op.kind == MeshOperation::SelectNone) {
            std::fill(selection.begin(), selection.end(), op.kind == MeshOperation::SelectAll);
            continue;
        }
        if (op.kind == MeshOperation::InvertSelection) {
            for (char& selected : selection) selected = !selected;
            continue;
        }

        int weightBone = -1;
        if (op.kind == MeshOperation::SelectWeights || op.kind == MeshOperation::SetWeight ||
            op.kind == MeshOperation::ShiftWeights) {
            if (src.numbones < 0 || src.localBone.size() != static_cast<size_t>(src.numbones))
                return fail("invalid source bone table");
            weightBone = FindWeightBone(src, op.name);
            if (weightBone < 0 && !reached) return fail("unknown source bone \"" + op.name + "\"");
            if (op.kind != MeshOperation::ShiftWeights &&
                (!std::isfinite(op.value) || op.value < 0.0f || op.value > 1.0f))
                return fail("weight or threshold must be between 0 and 1");
        }

        if (op.kind == MeshOperation::SelectStream || op.kind == MeshOperation::SelectMaterial ||
            op.kind == MeshOperation::SelectMesh || op.kind == MeshOperation::SelectMeshByStream ||
            op.kind == MeshOperation::SelectWeights || op.kind == MeshOperation::SelectBox ||
            op.kind == MeshOperation::SelectSphere || op.kind == MeshOperation::SelectFaces) {
            std::vector<char> matches(selection.size(), 0);
            if (op.kind == MeshOperation::SelectFaces) {
                if (const char* problem = CheckSelectionRay(op.ray))
                    return fail(std::string("select faces: ") + problem);
                if (HasSelectionRay(op.ray)) {
                    const auto faces = AbsoluteFaces(src);
                    int hitFace = -1;
                    float hitDistance = 0.0f;
                    if (CastSelectionRay(src, op.ray, faces, hitFace, hitDistance)) {
                        if (op.selectLinked) {
                            SelectLinkedFaces(src, faces, hitFace, matches);
                        } else {
                            const MFace& mf = faces[static_cast<size_t>(hitFace)];
                            matches[mf.a] = 1;
                            matches[mf.b] = 1;
                            matches[mf.c] = 1;
                        }
                    }
                }
            } else if (op.kind == MeshOperation::SelectBox || op.kind == MeshOperation::SelectSphere) {
                const bool sphere = op.kind == MeshOperation::SelectSphere;
                if (const char* problem = CheckSelectionVolume(op.volume, sphere))
                    return fail(std::string(sphere ? "select sphere: " : "select box: ") + problem);
                for (size_t i = 0; i < matches.size(); ++i)
                    matches[i] = InsideSelectionVolume(op.volume, sphere, src.vertex[i].position);
            } else if (op.kind == MeshOperation::SelectWeights) {
                // A Meshes band edit on a mesh without the bone matches nothing.
                std::vector<char> bones(src.numbones, 0);
                if (weightBone >= 0) bones[weightBone] = 1;
                if (op.selectChildren && weightBone >= 0)
                    for (int i = weightBone + 1; i < src.numbones; ++i) {
                        const int parent = src.localBone[i].parent;
                        if (parent >= 0 && parent < i) bones[i] = bones[parent];
                    }

                for (size_t i = 0; i < matches.size(); ++i) {
                    const SrcBoneWeight& weights = src.vertex[i].boneweight;
                    if (!ValidBoneWeights(src, weights)) return fail("invalid vertex bone weights");
                    for (int j = 0; j < weights.numbones; ++j)
                        if (bones[weights.bone[j]] && weights.weight[j] > op.value)
                            matches[i] = 1;
                }
            } else if (op.kind == MeshOperation::SelectStream) {
                const Source::EditStream* stream = FindEditStream(
                    src, op.name, op.channel < 0 ? EditStreamKind::Float : EditStreamKind::Channel, op.channel);
                if (!stream && !reached) return fail("no kept mesh has stream \"" + op.name + "\"");
                for (size_t i = 0; stream && i < matches.size(); ++i)
                    matches[i] = std::isfinite(stream->values[i]) && stream->values[i] >= op.value;
            } else if (op.kind == MeshOperation::SelectMaterial) {
                std::vector<char> matchedMaterials(mats.materialToTexture.size());
                for (size_t material = 0; material < matchedMaterials.size(); ++material)
                    matchedMaterials[material] = MaterialMatches(
                        mats.textures[mats.materialToTexture[material]].name, op.materials, op.contains);
                for (size_t i = 0; i < matches.size(); ++i) {
                    const int material = src.vertex[i].material;
                    matches[i] = material >= 0 && static_cast<size_t>(material) < matchedMaterials.size() &&
                                 matchedMaterials[material];
                }
            } else {
                std::vector<char> matchedMeshes(src.editMeshes.size());
                for (size_t i = 0; i < src.editMeshes.size(); ++i) {
                    const auto& mesh = src.editMeshes[i];
                    matchedMeshes[i] = op.kind == MeshOperation::SelectMesh
                        ? (op.contains
                            ? ContainsNoCase(mesh.name, op.name) || ContainsNoCase(mesh.dagName, op.name)
                            : _stricmp(mesh.name.c_str(), op.name.c_str()) == 0 ||
                              _stricmp(mesh.dagName.c_str(), op.name.c_str()) == 0)
                        : std::any_of(mesh.streams.begin(), mesh.streams.end(),
                            [&](const std::string& name) { return _stricmp(name.c_str(), op.name.c_str()) == 0; });
                }
                for (size_t i = 0; i < src.vertexEditMesh.size(); ++i)
                    matches[i] = matchedMeshes[src.vertexEditMesh[i]];
                for (const auto& [vertex, mesh] : src.extraEditMeshes)
                    matches[vertex] = matches[vertex] || matchedMeshes[mesh];
            }

            const bool matchedAny = std::find(matches.begin(), matches.end(), 1) != matches.end();
            if (reached) {
                if (matchedAny) (*reached)[step] = 1;
            } else if (!op.ignoreSelectWarn && !matchedAny) {
                pulse::diag::Location at = pulse::diag::Current();
                at.line = op.line;
                pulse::diag::WarnAtf(at, "$meshedit: %s: no vertices matched", SelectorName(op));
            }

            for (size_t i = 0; i < selection.size(); ++i) {
                if (op.combine == SelectionCombine::Add) selection[i] = selection[i] || matches[i];
                else if (op.combine == SelectionCombine::Subtract) selection[i] = selection[i] && !matches[i];
                else selection[i] = selection[i] && matches[i];
            }
            continue;
        }

        if (op.kind == MeshOperation::SetWeight || op.kind == MeshOperation::ShiftWeights) {
            const bool shift = op.kind == MeshOperation::ShiftWeights;
            int residual = -1;
            Vector3 origin, axis;
            double lengthSquared = 0.0;
            if (shift) {
                if (!op.residualBone.empty()) {
                    residual = FindWeightBone(src, op.residualBone);
                    if (residual < 0) return fail("unknown residual bone \"" + op.residualBone + "\"");
                }
                if (src.boneToPose.size() != static_cast<size_t>(src.numbones))
                    return fail("missing source bind transforms");

                matrix3x4 rotation;
                pm::AngleMatrixDeg(op.angles, rotation);
                origin = pm::VectorTransform(Vector3{}, src.boneToPose[weightBone]);
                axis = pm::VectorRotate(op.offset, rotation);
                if (!op.worldAxes) axis = pm::VectorRotate(axis, src.boneToPose[weightBone]);
                if (!std::isfinite(origin.x) || !std::isfinite(origin.y) || !std::isfinite(origin.z) ||
                    !std::isfinite(axis.x) || !std::isfinite(axis.y) || !std::isfinite(axis.z))
                    return fail("shift produces a non-finite ramp");
                lengthSquared = static_cast<double>(axis.x) * axis.x +
                                static_cast<double>(axis.y) * axis.y +
                                static_cast<double>(axis.z) * axis.z;
                if (lengthSquared == 0.0 || residual == weightBone) continue;
            }

            size_t noRecipient = 0, full = 0;
            for (size_t i = 0; i < src.vertex.size(); ++i) {
                if (!shift && !selection[i]) continue;
                SrcVertex& vertex = src.vertex[i];
                SrcBoneWeight& weights = vertex.boneweight;
                if (!ValidBoneWeights(src, weights)) return fail("invalid vertex bone weights");

                WeightEditResult result;
                if (shift) {
                    const int slot = FindWeightSlot(weights, weightBone);
                    if (slot < 0 || weights.weight[slot] <= 0.0f) continue;
                    const Vector3& position = vertex.position;
                    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
                        !std::isfinite(position.z))
                        return fail("shift requires finite vertex positions");
                    const double projection = (static_cast<double>(position.x) - origin.x) * axis.x +
                                              (static_cast<double>(position.y) - origin.y) * axis.y +
                                              (static_cast<double>(position.z) - origin.z) * axis.z;
                    const float blend = static_cast<float>(
                        std::clamp(1.0 - projection / lengthSquared, 0.0, 1.0));
                    const float moved = weights.weight[slot] * blend;
                    if (moved <= 0.0f) continue;
                    result = TransferBoneWeight(weights, slot, residual, moved);
                } else {
                    result = SetBoneWeight(weights, weightBone, op.value);
                }
                if (result == WeightEditResult::NoRecipient) ++noRecipient;
                if (result == WeightEditResult::Full) ++full;
            }
            if (noRecipient || full) {
                pulse::diag::Location at = pulse::diag::Current();
                at.line = op.line;
                pulse::diag::WarnAtf(at, "$meshedit: %s \"%s\": left vertices unchanged "
                                     "(%zu without another positive influence, %zu at the influence limit)",
                                     shift ? "$shiftweights" : "$setweight",
                                     op.name.c_str(), noRecipient, full);
            }
            continue;
        }
        if (std::find(selection.begin(), selection.end(), 1) == selection.end()) continue;

        if (op.kind == MeshOperation::SwitchUV) {
            const Source::EditStream* uv[2] = {FindEditStream(src, op.name, EditStreamKind::UV, 0),
                                               FindEditStream(src, op.name, EditStreamKind::UV, 1)};
            if (!uv[0] || !uv[1]) return fail("no kept mesh has UV stream \"" + op.name + "\"");
            for (size_t i = 0; i < selection.size(); ++i)
                if (selection[i] && (!std::isfinite(uv[0]->values[i]) || !std::isfinite(uv[1]->values[i])))
                    return fail(MissingStreamError(src, selection, {uv[0], uv[1]},
                                                   "UV stream \"" + op.name + "\""));
            for (size_t i = 0; i < selection.size(); ++i)
                if (selection[i]) src.vertex[i].texcoord = {uv[0]->values[i], uv[1]->values[i]};
            tangentsDirty = true;
            continue;
        }

        if (op.kind == MeshOperation::Weld) {
            WeldVertices(src, selection, op.value, op.sharpEdges);
            tangentsDirty = true;
            continue;
        }
        if (op.kind == MeshOperation::Inflate) {
            if (op.value == 0.0f) continue;
            std::vector<Vector3> push;
            std::vector<float> distance;
            { PULSE_PERF("meshedit", "  inflate: hull normals");
              InflationVectors(src, op.value, op.thicknessClamp, selection, push, distance); }

            const Source::EditStream* weight = nullptr;
            if (!op.weightStream.empty()) {
                weight = FindEditStream(src, op.weightStream,
                                        op.weightChannel < 0 ? EditStreamKind::Float : EditStreamKind::Channel,
                                        op.weightChannel);
                if (!weight) return fail("no kept mesh has stream \"" + op.weightStream + "\"");
            }

            const bool fromStream = !op.directionStream.empty();
            std::vector<Vector3> streamPush;
            if (fromStream) {
                std::string error;
                PULSE_PERF("meshedit", "  inflate: stream directions");
                if (!StreamDirections(src, op, selection, streamPush, error)) return fail(error);
            }

            for (size_t i = 0; i < push.size(); ++i) {
                if (fromStream) {
                    push[i] = streamPush[i];
                } else if (!op.hull) {
                    push[i] = src.vertex[i].normal;
                    pm::VectorNormalize(push[i]);
                }
                distance[i] *= op.value;
                if (weight && selection[i]) {
                    if (!std::isfinite(weight->values[i]))
                        return fail(MissingStreamError(src, selection, {weight},
                                                       "stream \"" + op.weightStream + "\""));
                    distance[i] *= weight->values[i];
                }
                const auto& p = src.vertex[i].position;
                if (selection[i] && (!std::isfinite(p.x + push[i].x * distance[i]) ||
                                     !std::isfinite(p.y + push[i].y * distance[i]) ||
                                     !std::isfinite(p.z + push[i].z * distance[i])))
                    return fail("inflate produces a non-finite position");
            }
            // a stream push is the morph base, as in hull mode: deltas tilt it
            ApplyInflation(src, selection, push, distance, op.hull || fromStream);
            tangentsDirty = true;
            continue;
        }

        auto faces = AbsoluteFaces(src);
        auto fullySelected = [&](const MFace& face) {
            return selection[face.a] && selection[face.b] && selection[face.c];
        };
        if (op.kind == MeshOperation::DeleteFaces || op.kind == MeshOperation::DeleteVertices) {
            faces.erase(std::remove_if(faces.begin(), faces.end(), [&](const MFace& face) {
                return op.kind == MeshOperation::DeleteFaces ? fullySelected(face)
                    : selection[face.a] || selection[face.b] || selection[face.c];
            }), faces.end());
            PruneEditVertices(src, faces, selection);
            RebuildEditMeshes(src, faces, selection);
            tangentsDirty = true;
            continue;
        }

        std::vector<char> pickedFaces(faces.size()), protectedVertices(src.vertex.size(), 0);
        size_t pickedCount = 0;
        for (size_t i = 0; i < faces.size(); ++i) {
            const auto& face = faces[i];
            pickedFaces[i] = fullySelected(face);
            if (pickedFaces[i]) ++pickedCount;
            else protectedVertices[face.a] = protectedVertices[face.b] = protectedVertices[face.c] = 1;
        }
        if (pickedCount == 0) {
            if (op.kind == MeshOperation::Duplicate && op.replaceSelection)
                std::fill(selection.begin(), selection.end(), 0);
            continue;
        }
        if (op.kind == MeshOperation::Duplicate &&
            pickedCount > static_cast<size_t>(lim::kMaxTriangles) - faces.size())
            return fail("duplicatemesh exceeds the triangle limit");

        int material = -1;
        if (op.kind == MeshOperation::ReplaceMaterial) {
            const int texture = mats.LookupTexture(op.name.c_str());
            if (mats.textures[texture].material < 0 && mats.materialToTexture.size() >= lim::kMaxSkins)
                return fail("replacematerial exceeds the material limit");
            material = mats.UseTextureAsMaterial(texture);
        }
        // old material -> "<name><suffix>", built for every material a picked face uses
        std::vector<int> suffixed;
        if (op.kind == MeshOperation::AddMaterialSuffix) {
            suffixed.assign(mats.materialToTexture.size(), -1);
            for (size_t i = 0; i < faces.size(); ++i) {
                const int from = faces[i].material;
                if (!pickedFaces[i] || from < 0 || suffixed[from] >= 0) continue;
                const auto& tex = mats.textures[mats.materialToTexture[from]];
                const int texture = mats.LookupTexture((tex.name + op.name).c_str(), tex.relative);
                if (mats.textures[texture].material < 0 && mats.materialToTexture.size() >= lim::kMaxSkins)
                    return fail("addmaterialsuffix exceeds the material limit");
                suffixed[from] = mats.UseTextureAsMaterial(texture);
            }
        }
        auto suffixedMaterial = [&](int from) {
            return from >= 0 && from < static_cast<int>(suffixed.size()) && suffixed[from] >= 0
                ? suffixed[from] : from;
        };

        std::vector<int> origins(src.vertex.size()), copied(src.vertex.size(), -1);
        std::vector<char> affected(src.vertex.size(), 0);
        for (size_t i = 0; i < origins.size(); ++i) origins[i] = static_cast<int>(i);
        for (size_t i = 0; i < pickedFaces.size(); ++i) {
            if (!pickedFaces[i]) continue;
            MFace face = faces[i];
            for (uint32_t* index : {&face.a, &face.b, &face.c}) {
                const int original = static_cast<int>(*index);
                if (op.kind == MeshOperation::Duplicate || protectedVertices[original]) {
                    if (copied[original] < 0) {
                        if (origins.size() >= static_cast<size_t>(lim::kMaxVerts))
                            return fail("operation exceeds the vertex limit");
                        copied[original] = static_cast<int>(origins.size());
                        origins.push_back(original);
                        affected.push_back(0);
                    }
                    *index = copied[original];
                }
                affected[*index] = 1;
            }
            if (op.kind == MeshOperation::Duplicate) faces.push_back(face);
            else {
                if (op.kind == MeshOperation::ReplaceMaterial) face.material = material;
                if (op.kind == MeshOperation::AddMaterialSuffix) face.material = suffixedMaterial(face.material);
                if (op.kind == MeshOperation::FlipNormals) std::swap(face.b, face.c);
                faces[i] = face;
            }
        }
        { PULSE_PERF("meshedit", "  edit: reindex"); ReindexEditVertices(src, origins, selection); }

        if (op.kind == MeshOperation::Duplicate && op.replaceSelection)
            selection = affected;
        if (op.kind == MeshOperation::ReplaceMaterial)
            for (size_t i = 0; i < affected.size(); ++i)
                if (affected[i]) src.vertex[i].material = material;
        if (op.kind == MeshOperation::AddMaterialSuffix)
            for (size_t i = 0; i < affected.size(); ++i)
                if (affected[i]) src.vertex[i].material = suffixedMaterial(src.vertex[i].material);
        if (op.kind == MeshOperation::FlipNormals) {
            for (size_t i = 0; i < affected.size(); ++i) {
                if (!affected[i]) continue;
                auto& v = src.vertex[i];
                v.normal = {-v.normal.x, -v.normal.y, -v.normal.z};
            }
            for (auto& morph : src.morphs)
                for (auto& va : morph.vanims)
                    if (affected[va.vertex]) va.normal = {-va.normal.x, -va.normal.y, -va.normal.z};
        }
        { PULSE_PERF("meshedit", "  edit: rebuild meshes"); RebuildEditMeshes(src, faces, selection); }
        tangentsDirty = true;
    }
    // once at the end: no operation reads tangents, and the recompute depends only on
    // the final geometry
    if (tangentsDirty) {
        PULSE_PERF("meshedit", "tangents");
        CalcModelTangentSpaces(src);
    }
    return true;
}

// ---------------------------------------------------------------------------
// MergeSources - see meshedit.h.
// ---------------------------------------------------------------------------

void SimplifyFaces(Source& dst, const Source& src, float factor, bool lockBorder,
                   const std::vector<bool>* skipMaterial, int onlyTag, bool rigAware) {
    // globalVertices is empty until RemapVerticesToGlobalBones, so the simplifier normally sees
    // bind-space positions - the same input stock studiomdl LOD path feeds it.
    const bool haveGlobal = src.globalVertices.size() >= src.vertex.size();
    const SrcVertex* pVertBase =
        haveGlobal ? src.globalVertices.data() : src.vertex.data();
    const size_t nAvailVerts =
        haveGlobal ? src.globalVertices.size() : src.vertex.size();

    const unsigned int options = lockBorder ? meshopt_SimplifyLockBorder : 0u;
    rigAware = rigAware && src.numbones > 1 &&
               src.boneToPose.size() >= static_cast<size_t>(src.numbones);

    // heap, not stack - kMaxSkins vectors is far past a thread's stack
    std::vector<std::vector<SrcFace>> meshFaces(lim::kMaxSkins);
    std::vector<std::vector<uint16_t>> meshTags(lim::kMaxSkins);
    const bool tagged = !src.faceTag.empty();
    float resultError = 0.0f;

    for (int mi = 0; mi < src.nummeshes; mi++) {
        const int matID = src.meshindex[mi];
        const SrcMesh& srcMesh = src.mesh[matID];
        if (srcMesh.numfaces == 0 || srcMesh.numvertices == 0 || nAvailVerts == 0)
            continue;
        if (skipMaterial && matID < static_cast<int>(skipMaterial->size()) &&
            (*skipMaterial)[matID])
            continue;

        // each tag group simplifies on its own so the tags stay exact
        std::vector<std::vector<unsigned int>> groups(tagged ? 256 : 1);
        for (int fi = 0; fi < srcMesh.numfaces; fi++) {
            const int f = srcMesh.faceoffset + fi;
            const SrcFace& face = src.face[f];
            std::vector<unsigned int>& grp = groups[tagged ? src.faceTag[f] : 0];
            grp.insert(grp.end(), {face.a, face.b, face.c});
        }

        // face indices are mesh-local, so hand over the mesh's own vertex slice.
        // SrcVertex leads with position, so &position + sizeof(SrcVertex) stride
        // walks the array correctly.
        const float* pPositions =
            reinterpret_cast<const float*>(&pVertBase[srcMesh.vertexoffset].position);

        // skin centroid (weighted bind-pose bone origins) as a quadric attribute,
        // so collapses across bones cost more and small limbs like fingers survive
        std::vector<float> skinAttr;
        if (rigAware) {
            const SrcVertex* mv = &pVertBase[srcMesh.vertexoffset];
            float lo[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, hi[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
            for (int vi = 0; vi < srcMesh.numvertices; vi++) {
                const float p[3] = {mv[vi].position.x, mv[vi].position.y, mv[vi].position.z};
                for (int k = 0; k < 3; k++) {
                    lo[k] = std::min(lo[k], p[k]);
                    hi[k] = std::max(hi[k], p[k]);
                }
            }
            const float extent = std::max({hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]});
            const float inv = extent > 0.0f ? 1.0f / extent : 0.0f;
            skinAttr.assign(static_cast<size_t>(srcMesh.numvertices) * 3, 0.0f);
            for (int vi = 0; vi < srcMesh.numvertices; vi++) {
                const auto& bw = mv[vi].boneweight;
                float* a = &skinAttr[static_cast<size_t>(vi) * 3];
                for (int i = 0; i < bw.numbones; i++) {
                    const int b = bw.bone[i];
                    if (b < 0 || b >= src.numbones)
                        continue;
                    const auto& m = src.boneToPose[b].m;
                    for (int k = 0; k < 3; k++)
                        a[k] += bw.weight[i] * m[k][3] * inv;
                }
            }
        }
        static const float kSkinWeights[3] = {1.0f, 1.0f, 1.0f};

        for (size_t g = 0; g < groups.size(); g++) {
            std::vector<unsigned int>& srcIdx = groups[g];
            if (srcIdx.empty())
                continue;
            std::vector<unsigned int> dstIdx(srcIdx.size());
            size_t newIdxCount = srcIdx.size();
            if (onlyTag >= 0 && static_cast<int>(g) != onlyTag) {
                dstIdx = srcIdx;
            } else {
                size_t targetIdx = static_cast<size_t>(static_cast<float>(srcIdx.size()) * factor);
                targetIdx = (targetIdx / 3) * 3;
                if (targetIdx < 3)
                    targetIdx = 3;
                PULSE_PERF("lod", "meshopt simplify (cpu)");
                if (rigAware)
                    newIdxCount = meshopt_simplifyWithAttributes(
                        dstIdx.data(), srcIdx.data(), srcIdx.size(), pPositions,
                        static_cast<size_t>(srcMesh.numvertices), sizeof(SrcVertex),
                        skinAttr.data(), 3 * sizeof(float), kSkinWeights, 3, nullptr, targetIdx,
                        1.0f, options | meshopt_SimplifyRegularize, &resultError);
                else
                    newIdxCount = meshopt_simplify(
                        dstIdx.data(), srcIdx.data(), srcIdx.size(), pPositions,
                        static_cast<size_t>(srcMesh.numvertices), sizeof(SrcVertex), targetIdx,
                        1.0f, options, &resultError);
            }
            for (size_t fi = 0; fi < newIdxCount / 3; fi++) {
                meshFaces[matID].push_back({dstIdx[fi * 3 + 0], dstIdx[fi * 3 + 1], dstIdx[fi * 3 + 2]});
                meshTags[matID].push_back(static_cast<uint16_t>(g));
            }
        }
    }

    // flatten back into one face array, meshes in the source's own order
    dst.face.clear();
    dst.faceTag.clear();
    for (int mi = 0; mi < src.nummeshes; mi++) {
        const int matID = src.meshindex[mi];
        SrcMesh& dstMesh = dst.mesh[matID];
        dstMesh.faceoffset = static_cast<int>(dst.face.size());
        dstMesh.numfaces = static_cast<int>(meshFaces[matID].size());
        dst.face.insert(dst.face.end(), meshFaces[matID].begin(), meshFaces[matID].end());
        if (tagged)
            dst.faceTag.insert(dst.faceTag.end(), meshTags[matID].begin(), meshTags[matID].end());
    }
}

void RemoveSmallMeshes(Source& src, float limit) {
    std::vector<SrcFace> faces;
    std::vector<uint16_t> tags;
    const bool tagged = !src.faceTag.empty();
    pulse::perf::Timer tIds("lod", "  smallmesh: position ids (cpu)");
    int numPositions = 0;
    const std::vector<int> posId = PositionIds(src, numPositions);
    std::vector<int> localId(numPositions, -1);
    tIds.Stop();

    for (int mi = 0; mi < src.nummeshes; ++mi) {
        SrcMesh& mesh = src.mesh[src.meshindex[mi]];
        const int firstFace = mesh.faceoffset;

        // faces touching each position, in face order: corner -> local position,
        // then a counting sort into one flat list
        std::vector<int> cornerPos(static_cast<size_t>(mesh.numfaces) * 3);
        std::vector<int> touched;
        for (int fi = 0; fi < mesh.numfaces; ++fi) {
            const SrcFace& face = src.face[firstFace + fi];
            const uint32_t corners[3] = {face.a, face.b, face.c};
            for (int k = 0; k < 3; ++k) {
                int& l = localId[posId[mesh.vertexoffset + corners[k]]];
                if (l < 0) {
                    l = static_cast<int>(touched.size());
                    touched.push_back(posId[mesh.vertexoffset + corners[k]]);
                }
                cornerPos[static_cast<size_t>(fi) * 3 + k] = l;
            }
        }
        std::vector<int> listStart(touched.size() + 1, 0);
        for (int l : cornerPos) ++listStart[l + 1];
        for (size_t i = 1; i < listStart.size(); ++i) listStart[i] += listStart[i - 1];
        std::vector<int> listFaces(cornerPos.size()), fill(listStart.begin(), listStart.end() - 1);
        for (size_t c = 0; c < cornerPos.size(); ++c)
            listFaces[fill[cornerPos[c]]++] = static_cast<int>(c / 3);
        for (int p : touched) localId[p] = -1;

        std::vector<char> seen(mesh.numfaces);
        mesh.faceoffset = static_cast<int>(faces.size());
        mesh.numfaces = 0;
        for (int start = 0; start < static_cast<int>(seen.size()); ++start) {
            if (seen[start])
                continue;
            std::vector<int> component{start};
            seen[start] = 1;
            Vector3 lo = src.vertex[mesh.vertexoffset + src.face[firstFace + start].a].position;
            Vector3 hi = lo;
            for (size_t i = 0; i < component.size(); ++i) {
                const SrcFace& face = src.face[firstFace + component[i]];
                const int f = component[i];
                for (int k = 0; k < 3; ++k) {
                    const uint32_t vi = k == 0 ? face.a : k == 1 ? face.b : face.c;
                    const Vector3& p = src.vertex[mesh.vertexoffset + vi].position;
                    lo.x = std::min(lo.x, p.x);
                    lo.y = std::min(lo.y, p.y);
                    lo.z = std::min(lo.z, p.z);
                    hi.x = std::max(hi.x, p.x);
                    hi.y = std::max(hi.y, p.y);
                    hi.z = std::max(hi.z, p.z);
                    const int l = cornerPos[static_cast<size_t>(f) * 3 + k];
                    for (int j = listStart[l]; j < listStart[l + 1]; ++j) {
                        const int next = listFaces[j];
                        if (!seen[next]) {
                            seen[next] = 1;
                            component.push_back(next);
                        }
                    }
                }
            }
            if (std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z}) < limit)
                continue;
            for (int fi : component) {
                faces.push_back(src.face[firstFace + fi]);
                if (tagged)
                    tags.push_back(src.faceTag[firstFace + fi]);
                ++mesh.numfaces;
            }
        }
    }
    src.face.swap(faces);
    if (tagged)
        src.faceTag.swap(tags);
}

bool MergeSources(const std::vector<Source*>& parts, Source& out, std::string* err) {
    auto fail = [&](const std::string& m) {
        if (err) *err = m;
        return false;
    };
    if (parts.empty())
        return fail("nothing to merge");

    // ---- skeleton: union by name. localBone is parent-before-child in every
    // part and a new bone is appended only after its parent has been, so the
    // merged list keeps that ordering - which is all the compile stage needs.
    std::vector<std::vector<int>> boneMap(parts.size());
    std::vector<SrcBonePose> bind; // merged BindPose frame 0
    for (size_t p = 0; p < parts.size(); ++p) {
        Source& s = *parts[p];
        const SourceAnim* sb = FindSourceAnim(s, "BindPose");
        if (!sb && !s.anims.empty())
            sb = &s.anims[0];
        const bool haveBind = sb && !sb->frames.empty() &&
                              sb->frames[0].size() == static_cast<size_t>(s.numbones);
        boneMap[p].assign(s.numbones, -1);
        for (int i = 0; i < s.numbones; ++i) {
            int found = -1;
            for (size_t j = 0; j < out.localBone.size(); ++j)
                if (_stricmp(out.localBone[j].name.c_str(), s.localBone[i].name.c_str()) == 0) {
                    found = static_cast<int>(j);
                    break;
                }
            if (found >= 0) {
                boneMap[p][i] = found;
                continue;
            }
            if (out.localBone.size() >= static_cast<size_t>(lim::kMaxSrcBones))
                return fail("merged mesh needs more than " + std::to_string(lim::kMaxSrcBones) +
                            " bones");
            LocalBone b = s.localBone[i];
            const int par = s.localBone[i].parent;
            b.parent = par >= 0 ? boneMap[p][par] : -1;
            boneMap[p][i] = static_cast<int>(out.localBone.size());
            out.localBone.push_back(std::move(b));
            bind.push_back(haveBind ? sb->frames[0][i] : SrcBonePose{});
        }
    }
    out.numbones = static_cast<int>(out.localBone.size());

    SourceAnim anim;
    anim.name = "BindPose";
    anim.numframes = 1;
    anim.frames.push_back(std::move(bind));
    out.anims.push_back(std::move(anim));

    // Build_Reference, exactly as the loaders run it after LoadBindPose
    const std::vector<SrcBonePose>& bp = out.anims[0].frames[0];
    out.boneToPose.resize(out.numbones);
    for (int i = 0; i < out.numbones; ++i) {
        pm::matrix3x4 m;
        pm::AngleMatrix(bp[i].rot, bp[i].pos, m);
        const int par = out.localBone[i].parent;
        out.boneToPose[i] = par < 0 ? m : pm::ConcatTransforms(out.boneToPose[par], m);
    }

    // ---- vertices: concatenate, then group by material. Every part is already
    // material-sorted, so one stable sort interleaves them material by material
    // and leaves each part's own order intact inside a material.
    size_t total = 0;
    for (const Source* s : parts)
        total += s->vertex.size();
    if (total > static_cast<size_t>(lim::kMaxVerts))
        return fail("merged mesh has " + std::to_string(total) + " vertices (max " +
                    std::to_string(lim::kMaxVerts) + ")");

    std::vector<std::pair<int, int>> order; // (part, part-local vertex)
    order.reserve(total);
    for (size_t p = 0; p < parts.size(); ++p)
        for (size_t i = 0; i < parts[p]->vertex.size(); ++i)
            order.emplace_back(static_cast<int>(p), static_cast<int>(i));
    std::stable_sort(order.begin(), order.end(),
                     [&](const std::pair<int, int>& a, const std::pair<int, int>& b) {
                         return parts[a.first]->vertex[a.second].material <
                                parts[b.first]->vertex[b.second].material;
                     });

    std::vector<std::vector<int>> vertMap(parts.size());
    for (size_t p = 0; p < parts.size(); ++p)
        vertMap[p].assign(parts[p]->vertex.size(), -1);
    out.vertex.resize(order.size());
    out.mergedParts.assign(parts.begin(), parts.end());
    out.vertexPart.assign(order.size(), 0);
    for (size_t i = 0; i < order.size(); ++i) {
        const int p = order[i].first;
        out.vertexPart[i] = p;
        SrcVertex& v = out.vertex[i];
        v = parts[p]->vertex[order[i].second];
        for (int b = 0; b < v.boneweight.numbones; ++b) {
            const int lb = v.boneweight.bone[b];
            v.boneweight.bone[b] =
                (lb >= 0 && lb < static_cast<int>(boneMap[p].size())) ? boneMap[p][lb] : 0;
        }
        vertMap[p][order[i].second] = static_cast<int>(i);
    }

    // ---- faces: part face indices are MESH-relative, so they go through the
    // part's own vertexoffset before the merged remap.
    std::vector<MFace> faces;
    for (size_t p = 0; p < parts.size(); ++p) {
        const Source& s = *parts[p];
        for (int mi = 0; mi < s.nummeshes; ++mi) {
            const int m = s.meshindex[mi];
            const SrcMesh& sm = s.mesh[m];
            for (int f = 0; f < sm.numfaces; ++f) {
                const SrcFace& sf = s.face[sm.faceoffset + f];
                faces.push_back({m,
                                 static_cast<uint32_t>(vertMap[p][sm.vertexoffset + sf.a]),
                                 static_cast<uint32_t>(vertMap[p][sm.vertexoffset + sf.b]),
                                 static_cast<uint32_t>(vertMap[p][sm.vertexoffset + sf.c])});
            }
        }
    }
    if (faces.size() > static_cast<size_t>(lim::kMaxTriangles))
        return fail("merged mesh has " + std::to_string(faces.size()) + " triangles (max " +
                    std::to_string(lim::kMaxTriangles) + ")");
    std::stable_sort(faces.begin(), faces.end(),
                     [](const MFace& a, const MFace& b) { return a.material < b.material; });

    FillMeshes(out, faces);

    // ---- delta shapes: one morph per NAME across the parts, so a flex authored
    // on both halves moves both. Vertex indices are model-relative, so they ride
    // the same remap the faces did.
    for (size_t p = 0; p < parts.size(); ++p) {
        for (const SrcMorphAnim& morph : parts[p]->morphs) {
            SrcMorphAnim* dst = nullptr;
            for (SrcMorphAnim& existing : out.morphs)
                if (_stricmp(existing.name.c_str(), morph.name.c_str()) == 0) {
                    dst = &existing;
                    break;
                }
            if (!dst) {
                out.morphs.push_back(SrcMorphAnim{});
                out.morphs.back().name = morph.name;
                dst = &out.morphs.back();
            }
            for (const SrcVertAnim& va : morph.vanims) {
                if (va.vertex < 0 || va.vertex >= static_cast<int>(vertMap[p].size()))
                    continue;
                SrcVertAnim d = va;
                d.vertex = vertMap[p][va.vertex];
                dst->vanims.push_back(d);
            }
        }
        if (parts[p]->hasBalanceData)
            out.hasBalanceData = true;
    }

    // AddFlexKeys: one key per delta state, already deduped by the loop above.
    // A part that split the delta stereo splits it for the merged mesh too - the
    // rig $datamodelflexes stamps on can still overrule it (flexreg.cpp).
    for (const SrcMorphAnim& morph : out.morphs) {
        SrcFlexKey key;
        key.name = morph.name;
        for (const Source* s : parts)
            for (const SrcFlexKey& k : s->flexkeys)
                if (_stricmp(k.name.c_str(), morph.name.c_str()) == 0) {
                    if (k.stereo)
                        key.stereo = true;
                    key.target1 = k.target1;
                }
        out.flexkeys.push_back(std::move(key));
    }

    out.kind = LoadKind::Model;
    return true;
}

} // namespace pulse::source
