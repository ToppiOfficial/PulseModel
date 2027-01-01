// simplify.cpp - whole-model LOD simplification. See simplify.h.

#include "source/simplify.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <unordered_map>
#include <vector>

#include "meshoptimizer.h"
#include "perf.h"

namespace pulse::source {

namespace {

// meshoptimizer's development-only debug option of the vendored v1.1 snapshot (simplifier.cpp): each result index
// carries its vertex kind in bits 28-30 and an open-edge flag for the edge to the next corner in bit 31.
constexpr unsigned int DebugOption = 1u << 30;
constexpr unsigned int DebugIndexMask = (1u << 28) - 1;

// Remove Coplanar Islands: an island counts as lying against a surface when its normal is within this angle of the
// surface's (cos 10 degrees) and each of its vertices projects inside one of the surface's triangles, with this slack.
constexpr float CoplanarCos = 0.98480775f;
constexpr float InsideSlack = 0.01f;
constexpr int SupportGridCells = 32; // along the model's largest extent

using PositionKey = std::array<std::uint32_t, 3>;

struct PositionKeyHash
{
    std::size_t operator()(const PositionKey& key) const
    {
        return (std::size_t(key[0]) * 73856093u) ^ (std::size_t(key[1]) * 19349663u) ^
               (std::size_t(key[2]) * 83492791u);
    }
};

PositionKey keyOf(const float* p)
{
    PositionKey key;
    for (int k = 0; k < 3; ++k) {
        const float value = p[k] == 0.0f ? 0.0f : p[k]; // -0 and +0 are one position
        std::memcpy(&key[std::size_t(k)], &value, sizeof(float));
    }
    return key;
}

using Cell = std::array<std::int64_t, 3>;

struct CellHash
{
    std::size_t operator()(const Cell& cell) const
    {
        return std::size_t(cell[0] * 73856093) ^ std::size_t(cell[1] * 19349663) ^ std::size_t(cell[2] * 83492791);
    }
};

Cell cellOf(const float* p, float size)
{
    return {std::int64_t(std::floor(p[0] / size)), std::int64_t(std::floor(p[1] / size)),
            std::int64_t(std::floor(p[2] / size))};
}

// Non-destructive weld: vertices within `tolerance` of an earlier vertex take its position in `positions`, which
// only the simplifier reads. The first vertex of each cluster keeps its own position.
void weldPositions(std::vector<float>& positions, float tolerance)
{
    const std::size_t count = positions.size() / 3;
    const float limit = tolerance * tolerance;
    std::unordered_map<Cell, std::vector<std::uint32_t>, CellHash> grid;

    for (std::size_t i = 0; i < count; ++i) {
        float* p = &positions[i * 3];
        const Cell cell = cellOf(p, tolerance);
        std::int64_t found = -1;

        for (std::int64_t dx = -1; dx <= 1 && found < 0; ++dx)
            for (std::int64_t dy = -1; dy <= 1 && found < 0; ++dy)
                for (std::int64_t dz = -1; dz <= 1 && found < 0; ++dz) {
                    const auto it = grid.find({cell[0] + dx, cell[1] + dy, cell[2] + dz});
                    if (it == grid.end()) continue;

                    for (const std::uint32_t other : it->second) {
                        const float* q = &positions[std::size_t(other) * 3];
                        const float x = p[0] - q[0], y = p[1] - q[1], z = p[2] - q[2];
                        if (x * x + y * y + z * z > limit) continue;

                        found = other;
                        break;
                    }
                }

        if (found < 0) grid[cell].push_back(std::uint32_t(i));
        else std::memcpy(p, &positions[std::size_t(found) * 3], sizeof(float) * 3);
    }
}

struct Plane
{
    std::array<float, 3> normal{};
    float area = 0.0f;
};

std::array<float, 3> sub(const float* a, const float* b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

std::array<float, 3> cross(const std::array<float, 3>& a, const std::array<float, 3>& b)
{
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

float dot(const std::array<float, 3>& a, const std::array<float, 3>& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

Plane planeOf(const float* a, const float* b, const float* c)
{
    Plane plane;
    plane.normal = cross(sub(b, a), sub(c, a));
    const float length = std::sqrt(dot(plane.normal, plane.normal));
    plane.area = length * 0.5f;
    if (length > 0.0f)
        for (float& value : plane.normal) value /= length;
    return plane;
}

// Whether `p` lies within `distance` of the triangle's plane and projects inside it.
bool againstTriangle(const float* p, const float* a, const float* b, const float* c, const Plane& plane, float distance)
{
    const auto ap = sub(p, a);
    if (std::fabs(dot(ap, plane.normal)) > distance) return false;

    const auto ab = sub(b, a), ac = sub(c, a);
    const float d00 = dot(ab, ab), d01 = dot(ab, ac), d11 = dot(ac, ac);
    const float d20 = dot(ap, ab), d21 = dot(ap, ac);
    const float denominator = d00 * d11 - d01 * d01;
    if (denominator <= 0.0f) return false;

    const float v = (d11 * d20 - d01 * d21) / denominator;
    const float w = (d00 * d21 - d01 * d20) / denominator;
    return v >= -InsideSlack && w >= -InsideSlack && v + w <= 1.0f + InsideSlack;
}

std::size_t findRoot(std::vector<std::size_t>& parent, std::size_t item)
{
    while (parent[item] != item) {
        parent[item] = parent[parent[item]];
        item = parent[item];
    }
    return item;
}

// Drops connected pieces that collapsed flat onto another piece of the mesh. Pieces connect through shared welded
// positions; the smallest pieces go first so two flat pieces lying on each other never both disappear.
int removeCoplanarIslands(std::vector<unsigned int>& indices, const std::vector<SrcVertex>& vertices,
                          const std::vector<std::size_t>& positionId, std::size_t positionCount, float distance,
                          float scale)
{
    using Vec = std::array<float, 3>;
    const std::size_t triangleCount = indices.size() / 3;
    const auto position = [&](std::size_t corner) { return &vertices[indices[corner]].position.x; };

    std::vector<std::size_t> parent(positionCount);
    std::iota(parent.begin(), parent.end(), std::size_t(0));
    for (std::size_t t = 0; t < triangleCount; ++t) {
        const std::size_t a = findRoot(parent, positionId[indices[t * 3]]);
        for (std::size_t k = 1; k < 3; ++k) {
            const std::size_t b = findRoot(parent, positionId[indices[t * 3 + k]]);
            if (a != b) parent[b] = a;
        }
    }

    std::vector<std::size_t> component(triangleCount);
    std::unordered_map<std::size_t, std::size_t> numberOf;
    for (std::size_t t = 0; t < triangleCount; ++t) {
        const std::size_t root = findRoot(parent, positionId[indices[t * 3]]);
        component[t] = numberOf.try_emplace(root, numberOf.size()).first->second;
    }
    const std::size_t pieceCount = numberOf.size();
    if (pieceCount < 2) return 0;

    // Each piece's area-weighted normal, then its thickness along it.
    std::vector<Plane> planes(triangleCount);
    std::vector<Vec> direction(pieceCount, Vec{0.0f, 0.0f, 0.0f});
    std::vector<float> area(pieceCount, 0.0f);
    for (std::size_t t = 0; t < triangleCount; ++t) {
        planes[t] = planeOf(position(t * 3), position(t * 3 + 1), position(t * 3 + 2));
        for (std::size_t k = 0; k < 3; ++k) direction[component[t]][k] += planes[t].normal[k] * planes[t].area;
        area[component[t]] += planes[t].area;
    }
    for (Vec& normal : direction) {
        const float length = std::sqrt(dot(normal, normal));
        if (length > 0.0f)
            for (float& value : normal) value /= length;
    }

    std::vector<std::array<float, 2>> span(pieceCount, {INFINITY, -INFINITY});
    for (std::size_t corner = 0; corner < indices.size(); ++corner) {
        const float* p = position(corner);
        const Vec& normal = direction[component[corner / 3]];
        const float along = p[0] * normal[0] + p[1] * normal[1] + p[2] * normal[2];
        auto& range = span[component[corner / 3]];
        range = {std::min(range[0], along), std::max(range[1], along)};
    }

    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < pieceCount; ++i)
        if (dot(direction[i], direction[i]) > 0.0f && span[i][1] - span[i][0] <= distance) order.push_back(i);
    if (order.empty()) return 0;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return area[a] < area[b]; });

    // Triangles by grid cell, so each island vertex only tests the triangles near it.
    const float cellSize = std::max(scale / float(SupportGridCells), distance * 4.0f);
    std::unordered_map<Cell, std::vector<std::size_t>, CellHash> grid;
    for (std::size_t t = 0; t < triangleCount; ++t) {
        float low[3], high[3];
        for (std::size_t k = 0; k < 3; ++k) {
            low[k] = std::min({position(t * 3)[k], position(t * 3 + 1)[k], position(t * 3 + 2)[k]}) - distance;
            high[k] = std::max({position(t * 3)[k], position(t * 3 + 1)[k], position(t * 3 + 2)[k]}) + distance;
        }
        const Cell from = cellOf(low, cellSize), to = cellOf(high, cellSize);
        for (std::int64_t x = from[0]; x <= to[0]; ++x)
            for (std::int64_t y = from[1]; y <= to[1]; ++y)
                for (std::int64_t z = from[2]; z <= to[2]; ++z) grid[{x, y, z}].push_back(t);
    }

    std::vector<std::vector<std::size_t>> members(pieceCount);
    for (std::size_t t = 0; t < triangleCount; ++t) members[component[t]].push_back(t);

    // An island goes when every corner lies against a parallel triangle of a piece that stays.
    std::vector<char> removed(pieceCount, 0);
    const auto supports = [&](std::size_t island, const float* p) {
        const auto cell = grid.find(cellOf(p, cellSize));
        if (cell == grid.end()) return false;

        return std::any_of(cell->second.begin(), cell->second.end(), [&](std::size_t other) {
            if (component[other] == island || removed[component[other]]) return false;
            if (std::fabs(dot(planes[other].normal, direction[island])) < CoplanarCos) return false;
            return againstTriangle(p, position(other * 3), position(other * 3 + 1), position(other * 3 + 2),
                                   planes[other], distance);
        });
    };
    int removedCount = 0;
    for (const std::size_t island : order) {
        const bool lying = std::all_of(members[island].begin(), members[island].end(), [&](std::size_t t) {
            return supports(island, position(t * 3)) && supports(island, position(t * 3 + 1)) &&
                   supports(island, position(t * 3 + 2));
        });
        if (!lying) continue;

        removed[island] = 1;
        ++removedCount;
    }
    if (!removedCount) return 0;

    std::size_t kept = 0;
    for (std::size_t t = 0; t < triangleCount; ++t) {
        if (removed[component[t]]) continue;
        for (std::size_t k = 0; k < 3; ++k) indices[kept * 3 + k] = indices[t * 3 + k];
        ++kept;
    }
    indices.resize(kept * 3);
    return removedCount;
}

} // namespace

void RemoveFaces(Source& model, const std::vector<bool>& materials, const std::vector<bool>& parts)
{
    const auto partRemoved = [&](const SrcMesh& mesh, const SrcFace& face) {
        const std::size_t vertex = std::size_t(mesh.vertexoffset) + face.a;
        if (vertex >= model.vertexPart.size()) return false;

        const int part = model.vertexPart[vertex];
        return part >= 0 && std::size_t(part) < parts.size() && parts[std::size_t(part)];
    };

    std::vector<SrcFace> faces;
    std::vector<uint16_t> tags;
    const bool tagged = !model.faceTag.empty();
    for (int mi = 0; mi < model.nummeshes; ++mi) {
        const int material = model.meshindex[std::size_t(mi)];
        SrcMesh& mesh = model.mesh[std::size_t(material)];
        const bool dropped = std::size_t(material) < materials.size() && materials[std::size_t(material)];
        const int first = mesh.faceoffset, count = mesh.numfaces;

        mesh.faceoffset = int(faces.size());
        for (int f = first; f < first + count && !dropped; ++f) {
            if (partRemoved(mesh, model.face[std::size_t(f)])) continue;

            faces.push_back(model.face[std::size_t(f)]);
            if (tagged) tags.push_back(model.faceTag[std::size_t(f)]);
        }
        mesh.numfaces = int(faces.size()) - mesh.faceoffset;
    }
    model.face = std::move(faces);
    model.faceTag = std::move(tags);
}

SimplifyResult SimplifyModel(Source& model, const SimplifySettings& settings, std::vector<SimplifyMark>* marks)
{
    PULSE_PERF("lod", "SimplifyModel (cpu)");
    SimplifyResult result;
    const std::size_t vertexCount = model.vertex.size();
    model.faceTag.clear();

    // One index buffer over every material; a vertex belongs to the material whose slice holds it.
    std::vector<unsigned int> indices;
    std::vector<int> owner(vertexCount, -1);
    for (int mi = 0; mi < model.nummeshes; ++mi) {
        const int material = model.meshindex[std::size_t(mi)];
        const SrcMesh& mesh = model.mesh[std::size_t(material)];
        for (int v = 0; v < mesh.numvertices; ++v) owner[std::size_t(mesh.vertexoffset + v)] = material;
        for (int f = 0; f < mesh.numfaces; ++f) {
            const SrcFace& face = model.face[std::size_t(mesh.faceoffset + f)];
            const unsigned int base = unsigned(mesh.vertexoffset);
            indices.insert(indices.end(), {base + face.a, base + face.b, base + face.c});
        }
    }
    result.trianglesBefore = result.trianglesAfter = int(indices.size() / 3);
    if (indices.empty() || vertexCount == 0) return result;

    std::vector<float> positions(vertexCount * 3);
    for (std::size_t i = 0; i < vertexCount; ++i)
        std::memcpy(&positions[i * 3], &model.vertex[i].position.x, sizeof(float) * 3);
    if (settings.weldVertices && settings.weldTolerance > 0.0f) weldPositions(positions, settings.weldTolerance);

    // Vertices at a position several materials share are protected, so Simplify Across Seams never merges materials.
    std::unordered_map<PositionKey, std::vector<std::uint32_t>, PositionKeyHash> atPosition;
    for (std::size_t i = 0; i < vertexCount; ++i) atPosition[keyOf(&positions[i * 3])].push_back(std::uint32_t(i));
    std::vector<unsigned char> lock(vertexCount, 0);
    std::vector<std::size_t> positionId(vertexCount, 0);
    std::size_t positionCount = 0;
    for (const auto& [key, group] : atPosition) {
        bool shared = false;
        for (const std::uint32_t v : group) shared |= owner[v] != owner[group.front()];
        for (const std::uint32_t v : group) {
            if (shared) lock[v] = meshopt_SimplifyVertex_Protect;
            positionId[v] = positionCount;
        }
        ++positionCount;
    }

    // Attributes: normal, uv, then the skin centroid (weighted bind-pose bone origins) on skinned models.
    const bool skinned = model.numbones > 1 && model.boneToPose.size() >= std::size_t(model.numbones);
    std::vector<float> weights;
    if (settings.attributeAware) {
        const float normal = settings.normalWeight, uv = settings.uvWeight;
        weights = {normal, normal, normal, uv, uv};
        if (skinned) weights.insert(weights.end(), {settings.jointWeight, settings.jointWeight, settings.jointWeight});
    }
    const std::size_t attributeCount = weights.size();
    std::vector<float> attributes(vertexCount * attributeCount);
    if (attributeCount) {
        float low[3] = {INFINITY, INFINITY, INFINITY}, high[3] = {-INFINITY, -INFINITY, -INFINITY};
        for (std::size_t i = 0; i < vertexCount; ++i)
            for (int k = 0; k < 3; ++k) {
                low[k] = std::min(low[k], positions[i * 3 + std::size_t(k)]);
                high[k] = std::max(high[k], positions[i * 3 + std::size_t(k)]);
            }
        const float extent = std::max({high[0] - low[0], high[1] - low[1], high[2] - low[2]});
        const float inverse = extent > 0.0f ? 1.0f / extent : 0.0f;

        for (std::size_t i = 0; i < vertexCount; ++i) {
            const SrcVertex& vertex = model.vertex[i];
            float* a = &attributes[i * attributeCount];
            a[0] = vertex.normal.x;
            a[1] = vertex.normal.y;
            a[2] = vertex.normal.z;
            a[3] = vertex.texcoord.x;
            a[4] = vertex.texcoord.y;
            if (!skinned) continue;

            for (int b = 0; b < vertex.boneweight.numbones; ++b) {
                const int bone = vertex.boneweight.bone[b];
                if (bone < 0 || bone >= model.numbones) continue;
                const auto& pose = model.boneToPose[std::size_t(bone)].m;
                for (int k = 0; k < 3; ++k) a[5 + k] += vertex.boneweight.weight[b] * pose[k][3] * inverse;
            }
        }
    }

    unsigned int options = 0;
    if (settings.lockBorder) options |= meshopt_SimplifyLockBorder;
    if (settings.prunePieces) options |= meshopt_SimplifyPrune;
    if (settings.acrossSeams) options |= meshopt_SimplifyPermissive;
    if (settings.regularize == Regularize::Light) options |= meshopt_SimplifyRegularizeLight;
    if (settings.regularize == Regularize::Normal) options |= meshopt_SimplifyRegularize;
    if (marks) options |= DebugOption;

    if (settings.removeSmallComponents)
        indices.resize(meshopt_simplifyPrune(indices.data(), indices.data(), indices.size(), positions.data(),
                                             vertexCount, sizeof(float) * 3, settings.maxError));

    const std::size_t wanted = std::size_t(double(result.trianglesBefore) * double(settings.targetTriangles)) * 3;
    const std::size_t target = std::min(wanted, indices.size());
    const float* attributeData = attributeCount ? attributes.data() : nullptr;
    const float* weightData = attributeCount ? weights.data() : nullptr;

    const std::vector<float> positionsBefore = settings.recomputeVertices ? positions : std::vector<float>{};
    const std::vector<float> attributesBefore = settings.recomputeVertices ? attributes : std::vector<float>{};
    if (settings.recomputeVertices) {
        float* updated = attributeCount ? attributes.data() : nullptr;
        indices.resize(meshopt_simplifyWithUpdate(indices.data(), indices.size(), positions.data(), vertexCount,
                                                  sizeof(float) * 3, updated, attributeCount * sizeof(float),
                                                  weightData, attributeCount, lock.data(), target, settings.maxError,
                                                  options, &result.error));
    } else {
        std::vector<unsigned int> simplified(indices.size());
        simplified.resize(meshopt_simplifyWithAttributes(simplified.data(), indices.data(), indices.size(),
                                                         positions.data(), vertexCount, sizeof(float) * 3,
                                                         attributeData, attributeCount * sizeof(float), weightData,
                                                         attributeCount, lock.data(), target, settings.maxError,
                                                         options, &result.error));
        indices = std::move(simplified);
    }

    if (marks) {
        std::vector<char> marked(vertexCount, 0);
        for (std::size_t i = 0; i < indices.size(); ++i) {
            const unsigned int value = indices[i];
            const unsigned int next = indices[i % 3 == 2 ? i - 2 : i + 1] & DebugIndexMask;
            const unsigned int vertex = value & DebugIndexMask;
            const auto kind = SimplifyKind((value >> 28) & 7u);
            if (value >> 31) marks->push_back({vertex, next, kind});
            if ((kind == SimplifyKind::Locked || kind == SimplifyKind::Complex) && !marked[vertex]) {
                marked[vertex] = 1;
                marks->push_back({vertex, vertex, kind});
            }
        }
        for (unsigned int& value : indices) value &= DebugIndexMask;
    }

    // Recompute Vertices: kept vertices the simplifier moved take its position, normal and uv.
    std::vector<char> moved(vertexCount, 0);
    bool anyMoved = false;
    if (settings.recomputeVertices)
        for (const unsigned int v : indices) {
            if (moved[v]) continue;

            const std::size_t at = std::size_t(v);
            const bool position = std::memcmp(&positions[at * 3], &positionsBefore[at * 3], sizeof(float) * 3) != 0;
            const float* now = attributeCount ? &attributes[at * attributeCount] : nullptr;
            const bool attribute = attributeCount &&
                std::memcmp(now, &attributesBefore[at * attributeCount], sizeof(float) * 5) != 0;
            if (!position && !attribute) continue;

            moved[v] = 1;
            anyMoved = true;
            SrcVertex& vertex = model.vertex[at];
            std::memcpy(&vertex.position.x, &positions[at * 3], sizeof(float) * 3);
            if (!attribute) continue;

            const float length = std::sqrt(now[0] * now[0] + now[1] * now[1] + now[2] * now[2]);
            if (length > 0.0f) vertex.normal = {now[0] / length, now[1] / length, now[2] / length};
            vertex.texcoord = {now[3], now[4]};
        }

    // A triangle takes the material most of its corners wear. A corner from another material moves to that
    // material's vertex at the same position; without one the triangle is dropped.
    const std::vector<float>& keyPositions = settings.recomputeVertices ? positionsBefore : positions;
    std::size_t kept = 0;
    for (std::size_t t = 0; t < indices.size() / 3; ++t) {
        unsigned int corner[3] = {indices[t * 3], indices[t * 3 + 1], indices[t * 3 + 2]};
        const int material = owner[corner[1]] == owner[corner[2]] ? owner[corner[1]] : owner[corner[0]];
        bool whole = true;
        for (unsigned int& c : corner) {
            if (owner[c] == material) continue;

            const auto& group = atPosition[keyOf(&keyPositions[std::size_t(c) * 3])];
            const auto match = std::find_if(group.begin(), group.end(),
                                            [&](std::uint32_t v) { return owner[v] == material; });
            if (match == group.end()) {
                whole = false;
                break;
            }
            c = *match;
            ++result.movedCorners;
        }
        if (!whole) {
            ++result.droppedTriangles;
            continue;
        }
        for (int k = 0; k < 3; ++k) indices[kept * 3 + std::size_t(k)] = corner[k];
        ++kept;
    }
    indices.resize(kept * 3);

    if (settings.removeCoplanarIslands) {
        const float scale = meshopt_simplifyScale(positions.data(), vertexCount, sizeof(float) * 3);
        float distance = settings.maxError * scale;
        if (settings.weldVertices) distance = std::max(distance, settings.weldTolerance);
        result.removedIslands =
            removeCoplanarIslands(indices, model.vertex, positionId, positionCount, distance, scale);
    }

    // Faces back into their material's slice, materials in the source's own order.
    std::vector<std::vector<SrcFace>> faces(model.mesh.size());
    for (std::size_t t = 0; t < indices.size() / 3; ++t) {
        const int material = owner[indices[t * 3]];
        const unsigned int base = unsigned(model.mesh[std::size_t(material)].vertexoffset);
        const SrcFace face{indices[t * 3] - base, indices[t * 3 + 1] - base, indices[t * 3 + 2] - base};
        faces[std::size_t(material)].push_back(face);
    }
    model.face.clear();
    for (int mi = 0; mi < model.nummeshes; ++mi) {
        const int material = model.meshindex[std::size_t(mi)];
        SrcMesh& mesh = model.mesh[std::size_t(material)];
        mesh.faceoffset = int(model.face.size());
        mesh.numfaces = int(faces[std::size_t(material)].size());
        model.face.insert(model.face.end(), faces[std::size_t(material)].begin(), faces[std::size_t(material)].end());
    }
    result.trianglesAfter = int(model.face.size());

    // Tangents follow the moved vertices; the others keep theirs, so they still match the root LOD exactly.
    if (anyMoved) {
        std::vector<Vector4> tangents(vertexCount);
        for (std::size_t i = 0; i < vertexCount; ++i) tangents[i] = model.vertex[i].tangentS;
        CalcModelTangentSpaces(model);
        for (std::size_t i = 0; i < vertexCount; ++i)
            if (!moved[i]) model.vertex[i].tangentS = tangents[i];
    }
    return result;
}

} // namespace pulse::source
