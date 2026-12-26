// skinning.cpp - vertex weights: remapping onto the bone table, the 3-weight fit and sorting.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "perf.h"

namespace pulse::compile::detail {

// Adds `weight` to the vertex's entry for `bone`, appending an entry when it has none.
static void AddInfluence(src::SrcBoneWeight& bw, int bone, float weight) {
    for (int i = 0; i < bw.numbones; ++i) {
        if (bw.bone[i] == bone) {
            bw.weight[i] += weight;
            return;
        }
    }
    bw.bone[bw.numbones] = bone;
    bw.weight[bw.numbones] = weight;
    ++bw.numbones;
}

// MapSourcesToGlobalBonetable
void MapSources(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    for (auto& sp : ctx.in->sources) {
        src::Source* pSource = sp.get();
        pSource->boneLocalToGlobal.assign(pSource->numbones, -1);
        pSource->boneGlobalToLocal.assign(m.bones.size(), -1);

        for (int j = 0; j < pSource->numbones; j++) {
            const int exact = FindGlobalBone(m, pSource->localBone[j].name);
            if (exact >= 0) {
                pSource->boneLocalToGlobal[j] = exact;
                pSource->boneGlobalToLocal[exact] = j;
                continue;
            }

            // No global bone of that name: borrow the nearest ancestor's, else the root.
            int global = -1;
            for (int n = pSource->localBone[j].parent; n != -1 && global == -1;
                 n = pSource->localBone[n].parent)
                global = FindGlobalBone(m, pSource->localBone[n].name);

            pSource->boneLocalToGlobal[j] = (global == -1) ? 0 : global;
        }
    }
}

// ---------------------------------------------------------------------------
// WarnBoneWeights: a drawn vertex without weight, or one on a bone the model lost with every
// bone above it, which MapSources puts on bone 0
// ---------------------------------------------------------------------------
static std::vector<char> LostBones(const CompiledModel& m, const src::Source& source) {
    std::vector<char> lost(source.numbones, 0);
    for (int j = 0; j < source.numbones; ++j) {
        int bone = j;
        while (bone != -1 && FindGlobalBone(m, source.localBone[bone].name) == -1)
            bone = source.localBone[bone].parent;
        lost[j] = bone == -1;
    }
    return lost;
}

// Why no bone takes part of a vertex's weight: the lost bone, or -1 for a vertex without weight.
static std::optional<int> VertexFault(const src::SrcBoneWeight& bw, const std::vector<char>& lost) {
    bool weighted = false;
    for (int i = 0; i < bw.numbones; ++i) {
        const float weight = bw.weight[i];
        const int bone = bw.bone[i];
        if (weight == 0.0f)
            continue;
        if (!std::isfinite(weight) || weight < 0.0f || bone < 0 || bone >= static_cast<int>(lost.size()))
            return -1;
        if (lost[bone])
            return bone;
        weighted = true;
    }
    return weighted ? std::nullopt : std::optional(-1);
}

// The faulty vertices one LOD of a model draws, by fault. The root LOD writes every vertex of its
// meshes, a lower one only those its faces use.
static std::map<int, std::set<int>> LodWeightFaults(const src::Source& source, const std::vector<char>& lost,
                                                    bool rootLod) {
    std::map<int, std::set<int>> faults;
    const auto check = [&](int vertex) {
        if (const auto fault = VertexFault(source.vertex[vertex].boneweight, lost))
            faults[*fault].insert(vertex);
    };

    for (int i = 0; i < source.nummeshes; ++i) {
        const src::SrcMesh& mesh = source.mesh[source.meshindex[i]];
        if (mesh.numfaces == 0)
            continue;

        if (rootLod) {
            for (int v = 0; v < mesh.numvertices; ++v)
                check(mesh.vertexoffset + v);
            continue;
        }
        for (int f = 0; f < mesh.numfaces; ++f) {
            const src::SrcFace& face = source.face[mesh.faceoffset + f];
            for (const uint32_t corner : {face.a, face.b, face.c})
                check(mesh.vertexoffset + static_cast<int>(corner));
        }
    }
    return faults;
}

void WarnBoneWeights(const Ctx& ctx) {
    struct Found {
        std::set<int> vertices;
        std::string bone, lods;
    };

    const CompiledModel& m = *ctx.out;
    for (const Model& model : m.models) {
        std::map<int, Found> faults;
        for (size_t lod = 0; lod < model.lodSources.size(); ++lod) {
            const src::Source* source = model.lodSources[lod];
            if (!source)
                continue;

            const std::string label = m.scriptLods[lod].IsShadow() ? "shadow LOD" : "LOD " + std::to_string(lod);
            for (const auto& [bone, vertices] : LodWeightFaults(*source, LostBones(m, *source), lod == 0)) {
                Found& found = faults[bone];
                found.vertices.insert(vertices.begin(), vertices.end());
                if (bone >= 0)
                    found.bone = source->localBone[bone].name;
                found.lods += (found.lods.empty() ? "" : ", ") + label;
            }
        }

        for (const auto& [bone, found] : faults) {
            const bool one = found.vertices.size() == 1;
            std::string text = "model \"" + model.name + "\": " + std::to_string(found.vertices.size()) +
                               (one ? " vertex " : " vertices ");
            if (found.bone.empty())
                text += one ? "has no bone weight" : "have no bone weight";
            else
                text += std::string(one ? "is" : "are") + " weighted to bone \"" + found.bone +
                        "\", which is not in the model and has no parent to take its weights";
            pulse::diag::WarnAt({}, text + " (" + found.lods + ")");
        }
    }
}

// ---------------------------------------------------------------------------
// RemapVerticesToGlobalBones + InitRemappedVertex
// ---------------------------------------------------------------------------
// The inputs skinning reads, compared bitwise so a match skins to the same bits.
static bool SameSkinInputs(const src::SrcVertex& a, const src::SrcVertex& b) {
    return std::memcmp(&a.position, &b.position, sizeof(a.position)) == 0 &&
           std::memcmp(&a.normal, &b.normal, sizeof(a.normal)) == 0 &&
           std::memcmp(&a.boneweight, &b.boneweight, sizeof(a.boneweight)) == 0;
}

void RemapVertices(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    struct Skinned {
        const src::Source* source;
        std::vector<matrix3x4> destBoneToWorld;
    };
    std::vector<Skinned> skinned;
    for (auto& sp : ctx.in->sources) {
        src::Source* pSource = sp.get();
        if (pSource->vertex.empty())
            continue;

        std::vector<matrix3x4> srcBoneToWorld;
        std::vector<matrix3x4> destBoneToWorld;
        { PULSE_PERF("remap verts", "bind transforms");
          BuildRawTransformsBind(ctx, pSource, srcBoneToWorld);
          TranslateAnimations(ctx, pSource, srcBoneToWorld, destBoneToWorld); }

        // a generated LOD copies its parent's vertex pool; reuse the parent's
        // skinned positions when every input matches bit for bit
        const src::Source* match = nullptr;
        { PULSE_PERF("remap verts", "reuse check");
          for (const Skinned& s : skinned) {
              const src::Source* o = s.source;
              if (o->vertex.size() != pSource->vertex.size() || o->numbones != pSource->numbones ||
                  o->boneLocalToGlobal != pSource->boneLocalToGlobal ||
                  s.destBoneToWorld.size() != destBoneToWorld.size() ||
                  std::memcmp(s.destBoneToWorld.data(), destBoneToWorld.data(),
                              destBoneToWorld.size() * sizeof(matrix3x4)) != 0)
                  continue;
              size_t j = 0;
              while (j < pSource->vertex.size() && SameSkinInputs(o->vertex[j], pSource->vertex[j])) ++j;
              if (j == pSource->vertex.size()) {
                  match = o;
                  break;
              }
          } }
        if (match) {
            PULSE_PERF("remap verts", "reuse skinned verts");
            pSource->globalVertices.resize(pSource->vertex.size());
            for (size_t j = 0; j < pSource->vertex.size(); j++) {
                src::SrcVertex& dst = pSource->globalVertices[j];
                const src::SrcVertex& from = match->globalVertices[j];
                dst = pSource->vertex[j];
                dst.position = from.position;
                dst.normal = from.normal;
                dst.boneweight = from.boneweight;
            }
            continue;
        }
        skinned.push_back({pSource, destBoneToWorld});

        PULSE_PERF("remap verts", "skin to global bones");
        pSource->globalVertices.clear();
        pSource->globalVertices.resize(pSource->vertex.size());

        for (size_t j = 0; j < pSource->vertex.size(); j++) {
            const src::SrcVertex& srcVertex = pSource->vertex[j];
            src::SrcVertex& dstVertex = pSource->globalVertices[j];
            dstVertex = srcVertex;
            dstVertex.boneweight = src::SrcBoneWeight{};

            Vector3 vdest{0, 0, 0};
            Vector3 ndest{0, 0, 0};

            // Skin through each influence's global bone: out of the source bind pose, into
            // the global one. Influences that land on the same global bone merge.
            const int influences = srcVertex.boneweight.numbones > lim::kMaxSrcBoneWeights
                                       ? lim::kMaxSrcBoneWeights
                                       : srcVertex.boneweight.numbones;

            for (int n = 0; n < influences; n++) {
                const int local = srcVertex.boneweight.bone[n];
                if (local < 0 || local >= pSource->numbones)
                    continue;

                const int global = pSource->boneLocalToGlobal[local];
                if (global == -1) {
                    // a bone with no global counterpart leaves the vertex where it is
                    vdest = srcVertex.position;
                    ndest = srcVertex.normal;
                    break;
                }
                if (global < 0 || global >= static_cast<int>(m.bones.size()))
                    continue;

                const float weight = srcVertex.boneweight.weight[n];
                AddInfluence(dstVertex.boneweight, global, weight);

                const matrix3x4& bindToWorld = destBoneToWorld[global];
                const matrix3x4& globalPose = m.bones[global].boneToPose;

                const Vector3 skinnedPos = pm::VectorTransform(
                    pm::VectorITransform(srcVertex.position, bindToWorld), globalPose);
                vdest = {vdest.x + weight * skinnedPos.x, vdest.y + weight * skinnedPos.y,
                         vdest.z + weight * skinnedPos.z};

                const Vector3 skinnedNormal = pm::VectorRotate(
                    pm::VectorIRotate(srcVertex.normal, bindToWorld), globalPose);
                ndest = {ndest.x + weight * skinnedNormal.x, ndest.y + weight * skinnedNormal.y,
                         ndest.z + weight * skinnedNormal.z};
            }

            dstVertex.position = vdest;
            pm::VectorNormalize(ndest);
            dstVertex.normal = ndest;
        }
    }
}

// min a'Ga - 2b'a over a >= 0, sum a = 1: best of the interior point, edges and corners.
static void SolveSimplex3(const double G[3][3], const double b[3], double a[3]) {
    auto quad = [&](const double u[3], const double w[3]) {
        double s = 0;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) s += u[i] * G[i][j] * w[j];
        return s;
    };
    auto cost = [&](const double x[3]) {
        return quad(x, x) - 2 * (b[0] * x[0] + b[1] * x[1] + b[2] * x[2]);
    };
    double bestCost = 1e300;
    auto consider = [&](const double x[3]) {
        if (x[0] < -1e-12 || x[1] < -1e-12 || x[2] < -1e-12) return;
        const double c = cost(x);
        if (c < bestCost) { bestCost = c; a[0] = x[0]; a[1] = x[1]; a[2] = x[2]; }
    };
    for (int i = 0; i < 3; ++i) {
        double x[3] = {0, 0, 0};
        x[i] = 1;
        consider(x);
    }
    for (int i = 0; i < 3; ++i) {
        const int j = (i + 1) % 3;
        double d[3] = {0, 0, 0}, ej[3] = {0, 0, 0};
        d[i] = 1; d[j] = -1; ej[j] = 1;
        const double dGd = quad(d, d);
        if (dGd < 1e-18) continue;
        const double t = std::min(1.0, std::max(0.0, (b[i] - b[j] - quad(d, ej)) / dGd));
        double x[3] = {0, 0, 0};
        x[i] = t; x[j] = 1 - t;
        consider(x);
    }
    const double d1[3] = {1, 0, -1}, d2[3] = {0, 1, -1}, e3[3] = {0, 0, 1};
    const double h11 = quad(d1, d1), h12 = quad(d1, d2), h22 = quad(d2, d2);
    const double r1 = b[0] - b[2] - quad(d1, e3), r2 = b[1] - b[2] - quad(d2, e3);
    const double det = h11 * h22 - h12 * h12;
    if (std::fabs(det) > 1e-18) {
        const double x[3] = {(r1 * h22 - r2 * h12) / det, (r2 * h11 - r1 * h12) / det,
                             1 - (r1 * h22 - r2 * h12) / det - (r2 * h11 - r1 * h12) / det};
        consider(x);
    }
}

// $fitboneweights: re-solves the 3 kept weights so the skinned position and normal match
// the full-weight skin over random poses. The pose-summed error is quadratic in the
// vertex position, so each bone pair is tabulated once and vertices never loop poses.
class WeightFitter {
public:
    WeightFitter(const CompiledModel& model, int poseCount)
        : nb_(static_cast<int>(model.bones.size())), np_(poseCount) {
        const std::vector<Bone>& bones = model.bones;
        for (int b = 0; b < nb_; ++b)
            if (bones[b].parent >= b) { nb_ = 0; return; }
        constexpr float kSigmaDeg = 8.0f;
        std::vector<matrix3x4> local(nb_), world(nb_);
        for (int b = 0; b < nb_; ++b)
            local[b] = bones[b].parent >= 0
                           ? ConcatTransforms(bones[bones[b].parent].poseToBone, bones[b].boneToPose)
                           : bones[b].boneToPose;
        // Bones the engine translates: a trigger pose that moves the helper, and
        // base-spring or boing jigglebones. Every other bone only rotates.
        std::vector<std::vector<Vector3>> triggerShift(nb_);
        for (const ProceduralBone& pb : model.proceduralbones) {
            if (pb.helper < 0 || pb.helper >= nb_) continue;
            for (const ProceduralBoneTrigger& t : pb.triggers) {
                const Vector3 d{t.pos.x - local[pb.helper].m[0][3], t.pos.y - local[pb.helper].m[1][3],
                                t.pos.z - local[pb.helper].m[2][3]};
                if (d.x * d.x + d.y * d.y + d.z * d.z > 1e-8f) triggerShift[pb.helper].push_back(d);
            }
        }
        std::vector<const JiggleBone*> springy(nb_, nullptr);
        for (const JiggleBone& jb : model.jigglebones)
            if (jb.bone >= 0 && jb.bone < nb_ && (jb.flags & (kJiggleHasBaseSpring | kJiggleIsBoing)))
                springy[jb.bone] = &jb;
        // uniform on +-sqrt(3)*sigma has the requested deviation; mt19937 output is portable
        std::mt19937 rng(0x9e3779b9u);
        auto rand01 = [&] { return (rng() >> 8) * (1.0f / 16777216.0f); };
        const float amp = 1.7320508f * kSigmaDeg;
        const float nudge = lim::kWeightFitNudge;
        poses_.resize(static_cast<size_t>(np_) * nb_);
        for (int p = 0; p < np_; ++p) {
            for (int b = 0; b < nb_; ++b) {
                float e[3];
                for (float& x : e) x = (rand01() * 2.0f - 1.0f) * amp;
                matrix3x4 r;
                AngleMatrixDeg(Vector3{e[0], e[1], e[2]}, r);
                matrix3x4 l = ConcatTransforms(local[b], r);
                Vector3 off;
                if (!triggerShift[b].empty()) {
                    const Vector3& d = triggerShift[b][rng() % triggerShift[b].size()];
                    const float t = rand01();
                    off = {d.x * t, d.y * t, d.z * t};
                }
                if (const JiggleBone* jb = springy[b]) {
                    // bone frame: x forward, y left, z up; limits clamp the nudge
                    auto within = [&](float lo, float hi) {
                        lo = std::max(lo, -nudge);
                        hi = std::min(hi, nudge);
                        return hi > lo ? lo + rand01() * (hi - lo) : 0.0f;
                    };
                    Vector3 o;
                    if (jb->flags & kJiggleHasBaseSpring)
                        o = {within(jb->baseMinForward, jb->baseMaxForward),
                             within(jb->baseMinLeft, jb->baseMaxLeft), within(jb->baseMinUp, jb->baseMaxUp)};
                    if (jb->flags & kJiggleIsBoing) {
                        Vector3 dir{rand01() * 2.0f - 1.0f, rand01() * 2.0f - 1.0f, rand01() * 2.0f - 1.0f};
                        const float len = std::sqrt(dir.x * dir.x + dir.y * dir.y + dir.z * dir.z);
                        if (len > 1e-4f) {
                            const float s = nudge * rand01() / len;
                            o.x += dir.x * s; o.y += dir.y * s; o.z += dir.z * s;
                        }
                    }
                    const Vector3 po = VectorRotate(o, local[b]);
                    off.x += po.x; off.y += po.y; off.z += po.z;
                }
                l.m[0][3] += off.x; l.m[1][3] += off.y; l.m[2][3] += off.z;
                world[b] = bones[b].parent >= 0 ? ConcatTransforms(world[bones[b].parent], l) : l;
                poses_[static_cast<size_t>(p) * nb_ + b] = ConcatTransforms(world[b], bones[b].poseToBone);
            }
        }
        pairs_.resize(static_cast<size_t>(nb_) * nb_);
    }

    bool usable() const { return nb_ > 0; }

    // fb/fw: the full influences; tb/tw: the trimmed 3, replaced by the fitted result.
    void Fit(const Vector3& pos, const Vector3& nrm, const int* fb, const float* fw, int n, int* tb, float* tw) {
        for (int i = 0; i < n; ++i) if (fb[i] < 0 || fb[i] >= nb_) return;
        for (int i = 0; i < 3; ++i) if (tb[i] < 0 || tb[i] >= nb_) return;
        double G[3][3], b[3] = {0, 0, 0};
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) G[i][j] = Gram(pos, nrm, tb[i], tb[j]);
            for (int k = 0; k < n; ++k) b[i] += fw[k] * Gram(pos, nrm, tb[i], fb[k]);
        }
        double a[3] = {tw[0], tw[1], tw[2]};
        auto cost = [&](const double x[3]) {
            double s = 0;
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) s += x[i] * G[i][j] * x[j];
                s -= 2 * b[i] * x[i];
            }
            return s;
        };
        double fit[3];
        SolveSimplex3(G, b, fit);
        if (cost(fit) >= cost(a)) return; // keep the trimmed weights
        int ob[3] = {tb[0], tb[1], tb[2]};
        float w[3] = {static_cast<float>(fit[0]), static_cast<float>(fit[1]), static_cast<float>(fit[2])};
        for (int pass = 0; pass < 2; ++pass)
            for (int i = 0; i < 2; ++i)
                if (w[i + 1] > w[i]) { std::swap(w[i], w[i + 1]); std::swap(ob[i], ob[i + 1]); }
        int cnt = 3;
        while (cnt > 1 && w[cnt - 1] < lim::kMinBoneWeight) --cnt;
        float sum = 0;
        for (int i = 0; i < cnt; ++i) sum += w[i];
        for (int i = 0; i < 3; ++i) { tb[i] = ob[i]; tw[i] = i < cnt ? w[i] / sum : 0.0f; }
    }

private:
    // sum over poses of (M_a v) . (M_b v) = v'Av + q.v + s
    struct Pair {
        double axx, ayy, azz, axy, axz, ayz, qx, qy, qz, s;
        bool ready = false;
    };

    // Position term plus the weighted normal term; a normal sees the rotation part only.
    double Gram(const Vector3& v, const Vector3& n, int a, int b) {
        if (a > b) std::swap(a, b);
        Pair& p = pairs_[static_cast<size_t>(a) * nb_ + b];
        if (!p.ready) Tabulate(a, b, p);
        auto quad = [&p](const Vector3& u) {
            return p.axx * u.x * u.x + p.ayy * u.y * u.y + p.azz * u.z * u.z + p.axy * u.x * u.y +
                   p.axz * u.x * u.z + p.ayz * u.y * u.z;
        };
        return quad(v) + p.qx * v.x + p.qy * v.y + p.qz * v.z + p.s +
               static_cast<double>(lim::kWeightFitNormalWeight) * quad(n);
    }

    void Tabulate(int a, int b, Pair& p) const {
        double m[3][3] = {}, q[3] = {}, s = 0;
        for (int k = 0; k < np_; ++k) {
            const matrix3x4& A = poses_[static_cast<size_t>(k) * nb_ + a];
            const matrix3x4& B = poses_[static_cast<size_t>(k) * nb_ + b];
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j)
                    for (int r = 0; r < 3; ++r) m[i][j] += A.m[r][i] * B.m[r][j];
                for (int r = 0; r < 3; ++r) q[i] += A.m[r][i] * B.m[r][3] + B.m[r][i] * A.m[r][3];
            }
            for (int r = 0; r < 3; ++r) s += A.m[r][3] * B.m[r][3];
        }
        p = {m[0][0], m[1][1], m[2][2], m[0][1] + m[1][0], m[0][2] + m[2][0], m[1][2] + m[2][1],
             q[0], q[1], q[2], s, true};
    }

    int nb_ = 0;
    int np_ = 0;
    std::vector<matrix3x4> poses_; // [pose][bone] skinning matrices
    std::vector<Pair> pairs_;      // [lo][hi], filled on first use
};

// Clip merged, collapsed-bone influences to the hardware limit and normalize.
void BalanceGlobalBoneWeights(Ctx& ctx) {
    // Props have a single bone, so only general models fit; the fitter is built on the
    // first vertex that has more than 3 influences.
    const bool fitWanted = ctx.in->fitBoneWeightPoses > 0 && ctx.in->archetype == Archetype::General;
    bool fitStarted = false;
    std::unique_ptr<WeightFitter> fitter;
    std::optional<pulse::perf::Timer> fitTimer;
    for (auto& sp : ctx.in->sources) {
        for (auto& v : sp->globalVertices) {
            if (v.boneweight.numbones <= 0 || v.boneweight.numbones > lim::kMaxSrcBoneWeights)
                continue;
            const int n = v.boneweight.numbones;
            int fb[lim::kMaxSrcBoneWeights];
            float fw[lim::kMaxSrcBoneWeights];
            if (fitWanted && !fitStarted && n > lim::kMaxBoneWeights) {
                fitStarted = true;
                fitTimer.emplace("pass", "FitBoneWeights");
                fitter = std::make_unique<WeightFitter>(*ctx.out, ctx.in->fitBoneWeightPoses);
                if (!fitter->usable()) {
                    pulse::diag::Warnf("$fitboneweights: bones are not parent-first, using the top 3 weights\n");
                    fitter.reset();
                }
            }
            const bool fit = fitter && n > lim::kMaxBoneWeights;
            if (fit) {
                std::copy(v.boneweight.bone, v.boneweight.bone + n, fb);
                std::copy(v.boneweight.weight, v.boneweight.weight + n, fw);
            }
            v.boneweight.numbones = src::SortAndBalanceBones(
                n, lim::kMaxBoneWeights, v.boneweight.bone, v.boneweight.weight);
            if (fit && v.boneweight.numbones == lim::kMaxBoneWeights) {
                fitter->Fit(v.position, v.normal, fb, fw, n, v.boneweight.bone, v.boneweight.weight);
                while (v.boneweight.numbones > 1 && v.boneweight.weight[v.boneweight.numbones - 1] <= 0.0f)
                    --v.boneweight.numbones;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// UnifyLODs - single-LOD path
// ---------------------------------------------------------------------------
// Stable insertion sort of the (bone, weight) pairs. `before(bone, weight, otherBone,
// otherWeight)` is true when the first pair must come strictly ahead of the second.
template <typename Before>
void SortBoneWeight(src::SrcBoneWeight& bw, Before before) {
    for (int i = 1; i < bw.numbones; ++i) {
        const int bone = bw.bone[i];
        const float weight = bw.weight[i];

        int slot = i;
        while (slot > 0 && before(bone, weight, bw.bone[slot - 1], bw.weight[slot - 1])) {
            bw.bone[slot] = bw.bone[slot - 1];
            bw.weight[slot] = bw.weight[slot - 1];
            --slot;
        }
        bw.bone[slot] = bone;
        bw.weight[slot] = weight;
    }
}

void SortBoneWeightByWeight(src::SrcBoneWeight& bw) {
    SortBoneWeight(bw, [](int, float weight, int, float otherWeight) { return weight > otherWeight; });
}

void SortBoneWeightByIndex(src::SrcBoneWeight& bw) {
    SortBoneWeight(bw, [](int bone, float, int otherBone, float) { return bone < otherBone; });
}

void CollapseBoneWeights(src::SrcBoneWeight& bw) {
    SortBoneWeightByIndex(bw);

    // Equal bones are now adjacent: fold each run into its first entry.
    int kept = 0;
    for (int i = 0; i < bw.numbones; ++i) {
        if (kept > 0 && bw.bone[kept - 1] == bw.bone[i]) {
            bw.weight[kept - 1] += bw.weight[i];
            continue;
        }
        bw.bone[kept] = bw.bone[i];
        bw.weight[kept] = bw.weight[i];
        ++kept;
    }
    bw.numbones = kept;
}

} // namespace pulse::compile::detail
