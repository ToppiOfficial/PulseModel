// fbxloader.cpp - PulseMDL
//
// See fbxloader.h. ufbx does the parsing; this file only maps its scene onto
// Source. The corner unify/sort/mesh build is shared with the SMD path
// (BuildUnifiedMeshes in source.h).

#include "strcompat.h"

#include "source/fbxloader.h"
#include "common/dependencies.h"
#include "common/diagnostic.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "math/math.h"
#include "pulselimits.h"
#include "ufbx.h"

namespace pm = pulse::math;
namespace lim = pulse::limits;

namespace pulse::source {

namespace {

// ufbx_matrix is column-major (m<row><col> named fields, 4 columns of 3);
// matrix3x4 is row-major float[3][4]. Same contents, transposed storage.
pm::matrix3x4 ToMatrix3x4(const ufbx_matrix& m) {
    pm::matrix3x4 o;
    for (int c = 0; c < 4; ++c)
        for (int r = 0; r < 3; ++r)
            o.m[r][c] = static_cast<float>(m.cols[c].v[r]);
    return o;
}

pm::Vector3 ToVec3(const ufbx_vec3& v) {
    return pm::Vector3{static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}

std::string Lowered(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

// DFS from the root so localBone[] is parents-before-children, which the
// compile stage's bind-matrix fold depends on. The FBX root and the empty
// container nodes above the skeleton (an exporter's "root" / "Armature" Null)
// are dropped - they are scene structure, not joints, and the DMX loader skips
// the same container dag. `inSkeleton` keeps that to the chain above the first
// real node: a Null *inside* a rig is a helper joint and stays.
void AddNodes(const ufbx_node* node, int parentIndex, bool inSkeleton, Source& out,
              std::unordered_map<uint32_t, int>& nodeToBone) {
    const bool isContainer = !node->attrib || node->attrib_type == UFBX_ELEMENT_EMPTY;
    int index = parentIndex;
    if (inSkeleton || !isContainer) {
        index = static_cast<int>(out.localBone.size());
        LocalBone lb;
        lb.name = std::string(node->name.data, node->name.length);
        lb.parent = parentIndex;
        // a mesh node is exporter structure, not a joint - same exemption the
        // DMX loader gives mesh dags
        lb.isNonSkeletal = node->mesh != nullptr;
        out.localBone.push_back(lb);
        nodeToBone[node->typed_id] = index;
        inSkeleton = true;
    }
    for (size_t i = 0; i < node->children.count; ++i)
        AddNodes(node->children.data[i], index, inSkeleton, out, nodeToBone);
}

// Parent-relative transform for a bone node, container-folded for a root (its
// FBX parent is a dropped container, so take world instead of losing it), with
// translation scaled. Same rule for the bind pose and every animated frame.
pm::matrix3x4 BoneLocal(const ufbx_node* node, bool isRoot, float scale) {
    pm::matrix3x4 local = ToMatrix3x4(isRoot ? node->node_to_world : node->node_to_parent);
    for (int r = 0; r < 3; ++r)
        local.m[r][3] *= scale;
    return local;
}

// Fill one frame's pose for every bone from an (evaluated) scene. A bone is a
// root when its FBX parent is not itself a mapped bone.
void SampleFrame(const ufbx_scene* scene, const std::unordered_map<uint32_t, int>& nodeToBone,
                 float scale, std::vector<SrcBonePose>& frame) {
    for (size_t i = 0; i < scene->nodes.count; ++i) {
        const ufbx_node* node = scene->nodes.data[i];
        auto it = nodeToBone.find(node->typed_id);
        if (it == nodeToBone.end())
            continue;
        const bool isRoot = !node->parent ||
                            nodeToBone.find(node->parent->typed_id) == nodeToBone.end();
        const pm::matrix3x4 local = BoneLocal(node, isRoot, scale);
        pm::MatrixAngles(local, frame[it->second].rot, frame[it->second].pos);
    }
}

// Bones merge by name, in any case, so nodes that share one at different places each need their own: the first keeps
// it and the others are numbered. Nodes at the same place stay one bone, such as a mesh on the joint it is named after.
void NumberRepeatedNodes(const ufbx_scene* scene, const std::unordered_map<uint32_t, int>& nodeToBone,
                         Source& out) {
    constexpr float kSamePlace = 1e-3f; // per matrix element, positions in file units
    const size_t count = out.localBone.size();

    // Rest transforms in file units, so an import scale never changes the names.
    std::vector<SrcBonePose> rest(count);
    SampleFrame(scene, nodeToBone, 1.0f, rest);
    std::vector<pm::matrix3x4> place(count);
    std::vector<std::string> shared(count);
    std::set<std::string> taken;
    for (size_t i = 0; i < count; ++i) {
        const LocalBone& bone = out.localBone[i];
        pm::AngleMatrix(rest[i].rot, rest[i].pos, place[i]);
        if (bone.parent >= 0)
            place[i] = pm::ConcatTransforms(place[bone.parent], place[i]);

        shared[i] = Lowered(bone.name);
        taken.insert(shared[i]);
    }

    // Joints go first, so a mesh never takes the name of one.
    std::unordered_map<std::string, std::vector<size_t>> named;
    for (const bool meshes : {false, true}) {
        for (size_t i = 0; i < count; ++i) {
            LocalBone& bone = out.localBone[i];
            if (bone.isNonSkeletal != meshes)
                continue;

            std::vector<size_t>& others = named[shared[i]];
            const auto same = std::find_if(others.begin(), others.end(), [&](size_t other) {
                return pm::MatricesAreEqual(place[other], place[i], kSamePlace);
            });
            if (same != others.end()) {
                bone.name = out.localBone[*same].name;
                continue;
            }

            if (!others.empty()) {
                const std::string base = bone.name;
                size_t number = others.size();
                do
                    bone.name = base + "_" + std::to_string(++number);
                while (!taken.insert(Lowered(bone.name)).second);
            }
            others.push_back(i);
        }
    }
}

// Rest transforms become the bind pose: an FBX exported in a pose
// other than its bind pose will bind wrong - the fix is ufbx_scene.poses
// (is_bind_pose) per skin cluster, added when a sample actually needs it.
void BuildSkeleton(const ufbx_scene* scene, float scale, Source& out,
                   std::unordered_map<uint32_t, int>& nodeToBone) {
    AddNodes(scene->root_node, -1, false, out, nodeToBone);
    NumberRepeatedNodes(scene, nodeToBone, out);
    out.numbones = static_cast<int>(out.localBone.size());

    SourceAnim anim;
    anim.name = "BindPose";
    anim.numframes = 1;
    anim.frames.assign(1, std::vector<SrcBonePose>(out.numbones));
    SampleFrame(scene, nodeToBone, scale, anim.frames[0]);

    // boneToPose is the bind-pose world fold, parents-before-children (ufbx
    // orders scene->nodes that way, which AddNodes also relies on).
    out.boneToPose.resize(out.numbones);
    for (size_t i = 0; i < scene->nodes.count; ++i) {
        const ufbx_node* node = scene->nodes.data[i];
        auto it = nodeToBone.find(node->typed_id);
        if (it == nodeToBone.end())
            continue;
        const int b = it->second;
        const int parent = out.localBone[b].parent;
        const pm::matrix3x4 local = BoneLocal(node, parent == -1, scale);
        out.boneToPose[b] =
            parent == -1 ? local : pm::ConcatTransforms(out.boneToPose[parent], local);
    }

    out.anims.push_back(std::move(anim));
}

// Each FBX take (ufbx_anim_stack) becomes one named SourceAnim, sampled at the
// scene's own frame rate. $animation/$sequence pick one with blockname; the
// default is the first non-BindPose clip.
bool LoadAnimStacks(const ufbx_scene* scene, float scale, Source& out, std::string* err,
                    const std::unordered_map<uint32_t, int>& nodeToBone) {
    double fps = scene->settings.frames_per_second;
    if (fps <= 0.0)
        fps = 30.0;

    for (size_t s = 0; s < scene->anim_stacks.count; ++s) {
        const ufbx_anim_stack* stack = scene->anim_stacks.data[s];
        int numframes = 1 + static_cast<int>(std::lround((stack->time_end - stack->time_begin) * fps));
        if (numframes < 1)
            numframes = 1;
        const std::string name(stack->name.data, stack->name.length);
        if (numframes > lim::kMaxAnimFrames) {
            if (err)
                *err = "animation \"" + name + "\" has " + std::to_string(numframes) +
                       " frames (max " + std::to_string(lim::kMaxAnimFrames) + ")";
            return false;
        }

        SourceAnim anim;
        anim.name = name;
        anim.startframe = 0;
        anim.endframe = numframes - 1;
        anim.numframes = numframes;
        anim.frames.assign(numframes, std::vector<SrcBonePose>(out.numbones));
        for (int f = 0; f < numframes; ++f) {
            const double time = stack->time_begin + static_cast<double>(f) / fps;
            ufbx_evaluate_opts eopts = {};
            ufbx_error everr;
            ufbx_scene* frameScene = ufbx_evaluate_scene(scene, stack->anim, time, &eopts, &everr);
            if (!frameScene) {
                if (err) {
                    char buf[1024];
                    ufbx_format_error(buf, sizeof(buf), &everr);
                    *err = buf;
                }
                return false;
            }
            SampleFrame(frameScene, nodeToBone, scale, anim.frames[f]);
            ufbx_free_scene(frameScene);
        }
        out.anims.push_back(std::move(anim));
    }
    return true;
}

// Per-corner skin weights. An unskinned mesh rides its own node bone.
SrcBoneWeight CornerWeights(const ufbx_mesh* mesh, const ufbx_skin_deformer* skin,
                            const std::vector<int>& clusterToBone, uint32_t index,
                            int meshBone) {
    SrcBoneWeight bw;
    if (skin) {
        const uint32_t vi = mesh->vertex_indices.data[index];
        const ufbx_skin_vertex& sv = skin->vertices.data[vi];
        int bones[lim::kMaxSrcBoneWeights];
        float weights[lim::kMaxSrcBoneWeights];
        int count = 0;
        for (uint32_t w = 0; w < sv.num_weights && count < lim::kMaxSrcBoneWeights; ++w) {
            const ufbx_skin_weight& sw = skin->weights.data[sv.weight_begin + w];
            const int bone = clusterToBone[sw.cluster_index];
            if (bone < 0 || sw.weight <= 0)
                continue;
            bones[count] = bone;
            weights[count] = static_cast<float>(sw.weight);
            ++count;
        }
        if (count > 0) {
            bw.numbones = SortAndBalanceBones(count, lim::kMaxSrcBoneWeights, bones, weights);
            for (int k = 0; k < bw.numbones; ++k) {
                bw.bone[k] = bones[k];
                bw.weight[k] = weights[k];
            }
            return bw;
        }
    }
    bw.numbones = 1;
    bw.bone[0] = meshBone;
    bw.weight[0] = 1.0f;
    return bw;
}

// What offset `k` of a blend shape moves its vertex by; false for one too small to count.
bool ShapeMove(const ufbx_node* node, const ufbx_blend_shape* shape, size_t k, float scale,
               pm::Vector3& pos, pm::Vector3& nrm) {
    // offsets are geometry-space directions, placed the same way the positions they displace were
    pos = ToVec3(ufbx_transform_direction(&node->geometry_to_world, shape->position_offsets.data[k]));
    pos.x *= scale; pos.y *= scale; pos.z *= scale;
    // Blender sizes normal_offsets to match but fills it with zeros, so in practice these arrive
    // empty; an exporter that does write them gets them through to ndelta.
    nrm = pm::Vector3{};
    if (k < shape->normal_offsets.count)
        nrm = ToVec3(ufbx_transform_direction(&node->geometry_to_world, shape->normal_offsets.data[k]));

    // Blender writes an offset entry for every vertex in the shape's group, noise included, where a
    // DMX delta state is sparse. Same thresholds the DMX exporter applies: a position delta counts
    // above 1e-5, a normal delta above a 1-dot of 1e-3, which for unit normals is |d|^2 >= 2e-3.
    const float posLen2 = pos.x * pos.x + pos.y * pos.y + pos.z * pos.z;
    const float nrmLen2 = nrm.x * nrm.x + nrm.y * nrm.y + nrm.z * nrm.z;
    return posLen2 > 1e-10f || nrmLen2 >= 2e-3f;
}

// Numbers the ways vertices move over every morph of the scene: equal numbers mean equal moves, 0 none.
// Vertices on one spot can part in a morph, and only those that never do may become one.
class MoveNumbers {
public:
    std::vector<int> Of(const ufbx_node* node, float scale) {
        const ufbx_mesh* mesh = node->mesh;
        std::vector<std::vector<float>> moves(mesh->num_vertices);
        for (size_t d = 0; d < mesh->blend_deformers.count; ++d) {
            const ufbx_blend_deformer* def = mesh->blend_deformers.data[d];
            for (size_t c = 0; c < def->channels.count; ++c) {
                const ufbx_blend_channel* chan = def->channels.data[c];
                const ufbx_blend_shape* shape = chan->target_shape;
                if (!shape)
                    continue;

                const std::string name(chan->name.data, chan->name.length);
                const int channel = channels_.emplace(name, static_cast<int>(channels_.size())).first->second;
                for (size_t k = 0; k < shape->num_offsets; ++k) {
                    const uint32_t v = shape->offset_vertices.data[k];
                    pm::Vector3 pos, nrm;
                    if (v >= mesh->num_vertices || !ShapeMove(node, shape, k, scale, pos, nrm))
                        continue;
                    moves[v].insert(moves[v].end(),
                                    {static_cast<float>(channel), pos.x, pos.y, pos.z, nrm.x, nrm.y, nrm.z});
                }
            }
        }

        std::vector<int> numbers(mesh->num_vertices, 0);
        for (size_t v = 0; v < moves.size(); ++v)
            if (!moves[v].empty())
                numbers[v] = known_.emplace(std::move(moves[v]), static_cast<int>(known_.size()) + 1).first->second;
        return numbers;
    }

private:
    std::map<std::string, int> channels_;
    std::map<std::vector<float>, int> known_;
};

// ---------------------------------------------------------------------------
// Blend shapes -> morphs. One blend channel is one delta state; its offsets are
// per logical vertex, so a delta fans out to every unified vertex that vertex
// became (a UV or material seam splits one source vertex into several).
//
// FBX carries no stereo balance channel, so every vertex takes the DMX loader's
// 1.0 default.
// ---------------------------------------------------------------------------
void LoadMorphs(const std::vector<const ufbx_node*>& meshes, const std::vector<int>& bases,
                const std::vector<std::vector<int>>& srcToUnified, float scale, Source& out) {
    // one morph per channel NAME - the same shape key can live on several
    // meshes, and the compile stage wants a single delta state driving them all
    for (size_t m = 0; m < meshes.size(); ++m) {
        const ufbx_node* node = meshes[m];
        const ufbx_mesh* mesh = node->mesh;
        for (size_t d = 0; d < mesh->blend_deformers.count; ++d) {
            const ufbx_blend_deformer* def = mesh->blend_deformers.data[d];
            for (size_t c = 0; c < def->channels.count; ++c) {
                const ufbx_blend_channel* chan = def->channels.data[c];
                const ufbx_blend_shape* shape = chan->target_shape;
                if (!shape || shape->num_offsets == 0)
                    continue;
                const std::string name = std::string(chan->name.data, chan->name.length);

                SrcMorphAnim* morph = nullptr;
                for (SrcMorphAnim& existing : out.morphs)
                    if (existing.name == name) { morph = &existing; break; }
                if (!morph) {
                    out.morphs.emplace_back();
                    morph = &out.morphs.back();
                    morph->name = name;
                }

                for (size_t k = 0; k < shape->num_offsets; ++k) {
                    const uint32_t v = shape->offset_vertices.data[k];
                    if (v >= mesh->num_vertices)
                        continue;
                    const int srcVertex = bases[m] + static_cast<int>(v);
                    if (srcVertex >= static_cast<int>(srcToUnified.size()))
                        continue;

                    pm::Vector3 pos, nrm;
                    if (!ShapeMove(node, shape, k, scale, pos, nrm))
                        continue;

                    for (int unified : srcToUnified[srcVertex]) {
                        SrcVertAnim va;
                        va.vertex = unified;
                        va.speed = 1.0f; // FBX carries no per-vertex morph speed/balance
                        va.side = 1.0f;
                        va.pos = pos;
                        va.normal = nrm;
                        morph->vanims.push_back(va);
                    }
                }
            }
        }
    }

    // Several source vertices can share a unified one; they move alike, so the first delta stands for all.
    for (SrcMorphAnim& morph : out.morphs) {
        std::vector<char> seen(out.vertex.size(), 0);
        morph.vanims.erase(std::remove_if(morph.vanims.begin(), morph.vanims.end(), [&seen](const SrcVertAnim& va) {
            const bool repeated = seen[va.vertex] != 0;
            seen[va.vertex] = 1;
            return repeated;
        }), morph.vanims.end());
    }

    // AddFlexKeys: one flexkey per delta state.
    for (const SrcMorphAnim& morph : out.morphs) {
        bool seen = false;
        for (const SrcFlexKey& key : out.flexkeys)
            if (_stricmp(key.name.c_str(), morph.name.c_str()) == 0) { seen = true; break; }
        if (!seen) {
            SrcFlexKey key;
            key.name = morph.name;
            out.flexkeys.push_back(std::move(key));
        }
    }
}

// The layer of one mesh that answers one requested data stream; both null when it has none.
struct StreamLayer {
    const ufbx_vertex_vec2* uv = nullptr;
    const ufbx_vertex_vec4* color = nullptr;
};

// An unnamed layer answers to the DMX-style name of its index.
std::string LayerName(const ufbx_string& name, const char* prefix, uint32_t index) {
    if (name.length)
        return std::string(name.data, name.length);
    return prefix + std::to_string(index);
}

std::vector<std::string> LayerNames(const ufbx_mesh* mesh) {
    std::vector<std::string> names;
    for (size_t i = 0; i < mesh->uv_sets.count; ++i) {
        const ufbx_uv_set& set = mesh->uv_sets.data[i];
        names.push_back(LayerName(set.name, "texcoord$", set.index));
    }
    for (size_t i = 0; i < mesh->color_sets.count; ++i) {
        const ufbx_color_set& set = mesh->color_sets.data[i];
        names.push_back(LayerName(set.name, "color$", set.index));
    }
    return names;
}

// UV streams read UV layers and channel streams read color layers; FBX has no float layer.
StreamLayer FindStreamLayer(const ufbx_mesh* mesh, const Source::EditStream& request) {
    StreamLayer layer;
    if (request.kind == EditStreamKind::UV) {
        for (size_t i = 0; i < mesh->uv_sets.count && !layer.uv; ++i) {
            const ufbx_uv_set& set = mesh->uv_sets.data[i];
            const std::string name = LayerName(set.name, "texcoord$", set.index);
            if (set.vertex_uv.exists && _stricmp(name.c_str(), request.name.c_str()) == 0)
                layer.uv = &set.vertex_uv;
        }
    } else if (request.kind == EditStreamKind::Channel) {
        for (size_t i = 0; i < mesh->color_sets.count && !layer.color; ++i) {
            const ufbx_color_set& set = mesh->color_sets.data[i];
            const std::string name = LayerName(set.name, "color$", set.index);
            if (set.vertex_color.exists && _stricmp(name.c_str(), request.name.c_str()) == 0)
                layer.color = &set.vertex_color;
        }
    }
    return layer;
}

// NaN without a layer; a UV stream flips V as the main UV does.
float StreamValue(const StreamLayer& layer, int component, uint32_t index) {
    if (layer.uv) {
        const ufbx_vec2 uv = ufbx_get_vertex_vec2(layer.uv, index);
        return component == 0 ? static_cast<float>(uv.x) : 1.0f - static_cast<float>(uv.y);
    }
    if (layer.color) {
        const ufbx_vec4 color = ufbx_get_vertex_vec4(layer.color, index);
        return static_cast<float>(color.v[component]);
    }
    return std::numeric_limits<float>::quiet_NaN();
}

// Layer names that differ only by case would all answer to one stream name; the first wins.
void WarnRepeatedLayers(const ufbx_mesh* mesh, const std::string& meshName) {
    const std::vector<std::string> names = LayerNames(mesh);
    for (size_t i = 1; i < names.size(); ++i)
        for (size_t j = 0; j < i; ++j)
            if (_stricmp(names[i].c_str(), names[j].c_str()) == 0) {
                pulse::diag::Warnf("mesh \"%s\" has more than one layer named \"%s\", using the first\n",
                                   meshName.c_str(), names[i].c_str());
                return;
            }
}

// One vertex can weld corners of several meshes: the first owns it, the rest are extras.
void RecordMeshIdentity(const std::vector<std::vector<int>>& srcToUnified,
                        const std::vector<int>& vertexMesh, Source& out) {
    out.vertexEditMesh.assign(out.vertex.size(), -1);
    std::vector<int> lastExtra(out.vertex.size(), -1);

    for (size_t source = 0; source < srcToUnified.size(); ++source) {
        const int mesh = vertexMesh[source];
        for (const int vertex : srcToUnified[source]) {
            int& owner = out.vertexEditMesh[vertex];
            if (owner < 0) {
                owner = mesh;
            } else if (owner != mesh && lastExtra[vertex] != mesh) {
                lastExtra[vertex] = mesh;
                out.extraEditMeshes.emplace_back(vertex, mesh);
            }
        }
    }
}

ufbx_load_opts LoadOptions() {
    ufbx_load_opts opts = {};
    // Source is right-handed Z-up; ADJUST_TRANSFORMS bakes the conversion into
    // each node so it survives dropping the root node.
    opts.target_axes = ufbx_axes_right_handed_z_up;
    opts.space_conversion = UFBX_SPACE_CONVERSION_ADJUST_TRANSFORMS;
    // FBX units are the author's problem ($scale / $upaxis), same as DMX.
    opts.target_unit_meters = 0.0f;
    // PRESERVE, not MODIFY_GEOMETRY: baking the geometry transform into the
    // mesh does NOT bake it into the blend shape offsets, so deltas would come
    // out short of the transform the base vertices already took. Everything
    // here goes through geometry_to_world, which carries it either way - and
    // PRESERVE also never injects the helper nodes AddNodes would see as bones.
    opts.geometry_transform_handling = UFBX_GEOMETRY_TRANSFORM_HANDLING_PRESERVE;
    opts.generate_missing_normals = true;
    opts.ignore_embedded = true;
    return opts;
}

bool LoadFbxScene(const ufbx_scene* scene, Source& out, MaterialTable& mats, float scale,
                  std::string* err, bool morphSource, MeshFilter* filter, bool animOnly) {
    std::unordered_map<uint32_t, int> nodeToBone;
    BuildSkeleton(scene, scale, out, nodeToBone);
    if (out.numbones <= 0) {
        if (err) *err = "the scene has no nodes";
        return false;
    }

    // Load takes for every kind, not just animOnly: the source cache treats a
    // higher LoadKind as a superset, so a mesh load must carry the anims too.
    if (!LoadAnimStacks(scene, scale, out, err, nodeToBone)) {
        return false;
    }

    if (animOnly) {
        return true;
    }

    // stream edits keep identity too, so a missing stream error can name the mesh
    const bool identity = filter && (filter->keepMeshIdentity || !filter->editStreams.empty());
    const bool trackSources = morphSource || identity;

    std::vector<TriInput> tris;
    std::vector<uint32_t> triIndices;
    // every mesh's logical vertices laid end to end, so one id space covers the
    // whole source. Morph deltas and mesh identity are looked up in it.
    std::vector<const ufbx_node*> keptMeshes;
    std::vector<int> meshBase;
    std::vector<int> vertexMesh; // per source vertex -> kept mesh
    int srcVertexCount = 0;
    MoveNumbers moveNumbers;

    // requested data streams, one value per triangle corner
    std::vector<Source::EditStream> cornerStreams;
    int cornerCount = 0;
    if (filter)
        for (const MeshFilter::EditStream& request : filter->editStreams)
            cornerStreams.push_back({request.name, {}, request.component, request.kind});

    for (size_t i = 0; i < scene->nodes.count; ++i) {
        const ufbx_node* node = scene->nodes.data[i];
        const ufbx_mesh* mesh = node->mesh;
        if (!mesh)
            continue;
        // a rejected mesh skips its geometry only - the node is already a bone
        if (filter && !filter->Keep(std::string(mesh->name.data, mesh->name.length),
                                    std::string(node->name.data, node->name.length)))
            continue;
        const int meshTag =
            filter ? filter->Tag(std::string(mesh->name.data, mesh->name.length),
                                 std::string(node->name.data, node->name.length))
                   : 0;
        const int meshBone = nodeToBone[node->typed_id];
        const int vertexBase = srcVertexCount;
        srcVertexCount += static_cast<int>(mesh->num_vertices);

        const int meshIndex = static_cast<int>(keptMeshes.size());
        keptMeshes.push_back(node);
        meshBase.push_back(vertexBase);

        if (identity) {
            out.editMeshes.push_back({std::string(mesh->name.data, mesh->name.length),
                                      std::string(node->name.data, node->name.length), {}});
            if (filter->selectMeshStreams)
                out.editMeshes.back().streams = LayerNames(mesh);
            vertexMesh.resize(srcVertexCount, meshIndex);
        }

        std::vector<StreamLayer> layers;
        if (!cornerStreams.empty()) {
            WarnRepeatedLayers(mesh, std::string(mesh->name.data, mesh->name.length));
            for (size_t s = 0; s < cornerStreams.size(); ++s) {
                layers.push_back(FindStreamLayer(mesh, cornerStreams[s]));
                if (layers[s].uv || layers[s].color)
                    filter->editStreams[s].found = true;
            }
        }

        // one deformer only - stacked skins are a rig authoring mistake here
        const ufbx_skin_deformer* skin =
            mesh->skin_deformers.count ? mesh->skin_deformers.data[0] : nullptr;
        std::vector<int> clusterToBone;
        if (skin) {
            clusterToBone.reserve(skin->clusters.count);
            for (size_t c = 0; c < skin->clusters.count; ++c) {
                const ufbx_node* bn = skin->clusters.data[c]->bone_node;
                auto it = bn ? nodeToBone.find(bn->typed_id) : nodeToBone.end();
                clusterToBone.push_back(it == nodeToBone.end() ? -1 : it->second);
            }
        }

        // per-instance materials win over the mesh's own list (ufbx note)
        const ufbx_material_list& matList =
            node->materials.count ? node->materials : mesh->materials;
        std::vector<int> materialIndex(matList.count, 0);
        for (size_t m = 0; m < matList.count; ++m) {
            const ufbx_string& name = matList.data[m]->name;
            std::string nm(name.data, name.length);
            // Relative-path flagged like DMX: no derived "models/<outname>/",
            // the empty cdmaterials entry resolves the name as authored.
            materialIndex[m] = mats.UseTextureAsMaterial(mats.LookupTexture(nm.c_str()));
        }

        const std::vector<int> moves = morphSource ? moveNumbers.Of(node, scale) : std::vector<int>();
        triIndices.resize(mesh->max_face_triangles * 3);
        for (size_t f = 0; f < mesh->faces.count; ++f) {
            const ufbx_face face = mesh->faces.data[f];
            int material = 0;
            if (mesh->face_material.count && !materialIndex.empty()) {
                const uint32_t mi = mesh->face_material.data[f];
                if (mi < materialIndex.size())
                    material = materialIndex[mi];
            } else if (!materialIndex.empty()) {
                material = materialIndex[0];
            }

            const uint32_t numTris =
                ufbx_triangulate_face(triIndices.data(), triIndices.size(), mesh, face);
            for (uint32_t t = 0; t < numTris; ++t) {
                TriInput tri;
                tri.material = material;
                tri.tag = meshTag;
                for (int j = 0; j < 3; ++j) {
                    const uint32_t index = triIndices[t * 3 + j];
                    TriCorner& corner = tri.v[j];
                    // Source vertices are model space; bones carry the same
                    // hierarchy, so both come from the node's world transform.
                    corner.position = ToVec3(ufbx_transform_position(
                        &node->geometry_to_world,
                        ufbx_get_vertex_vec3(&mesh->vertex_position, index)));
                    corner.position.x *= scale;
                    corner.position.y *= scale;
                    corner.position.z *= scale;
                    if (mesh->vertex_normal.exists) {
                        corner.normal = ToVec3(ufbx_transform_direction(
                            &node->geometry_to_world,
                            ufbx_get_vertex_vec3(&mesh->vertex_normal, index)));
                        pm::VectorNormalize(corner.normal);
                    }
                    if (mesh->vertex_uv.exists) {
                        const ufbx_vec2 uv = ufbx_get_vertex_vec2(&mesh->vertex_uv, index);
                        corner.texcoord = pm::Vector2{static_cast<float>(uv.x),
                                                      1.0f - static_cast<float>(uv.y)};
                    }
                    corner.boneweight =
                        CornerWeights(mesh, skin, clusterToBone, index, meshBone);
                    if (trackSources)
                        corner.srcVertex =
                            vertexBase + static_cast<int>(mesh->vertex_indices.data[index]);
                    if (!moves.empty())
                        corner.moves = moves[mesh->vertex_indices.data[index]];

                    if (layers.empty())
                        continue;
                    corner.streamCorner = cornerCount++;
                    for (size_t s = 0; s < cornerStreams.size(); ++s) {
                        const float value = StreamValue(layers[s], cornerStreams[s].component, index);
                        if ((layers[s].uv || layers[s].color) && !std::isfinite(value)) {
                            if (err)
                                *err = std::string(layers[s].uv ? "invalid UV stream \""
                                                                : "invalid vector stream \"") +
                                       cornerStreams[s].name + "\" on mesh \"" +
                                       std::string(mesh->name.data, mesh->name.length) + "\"";
                            return false;
                        }
                        cornerStreams[s].values.push_back(value);
                    }
                }
                tris.push_back(tri);
            }
        }
    }

    std::vector<std::vector<int>> srcToUnified;
    BuildUnifiedMeshes(tris, out, trackSources ? &srcToUnified : nullptr,
                       cornerStreams.empty() ? nullptr : &cornerStreams);
    if (identity)
        RecordMeshIdentity(srcToUnified, vertexMesh, out);
    if (morphSource)
        LoadMorphs(keptMeshes, meshBase, srcToUnified, scale, out);

    return true;
}

// Frees the scene ufbx returned, or reports why there is none.
bool TakeScene(ufbx_scene* loaded, const ufbx_error& error, Source& out, MaterialTable& mats,
               float scale, std::string* err, bool morphSource, MeshFilter* filter, bool animOnly) {
    const std::unique_ptr<ufbx_scene, decltype(&ufbx_free_scene)> scene(loaded, &ufbx_free_scene);
    if (!scene) {
        if (err) {
            char buf[1024];
            ufbx_format_error(buf, sizeof(buf), &error);
            *err = buf;
        }
        return false;
    }

    return LoadFbxScene(scene.get(), out, mats, scale, err, morphSource, filter, animOnly);
}

} // namespace

bool LoadFbxSource(const std::string& path, Source& out, MaterialTable& mats, float scale,
                   std::string* err, bool morphSource, MeshFilter* filter, bool animOnly) {
    const ufbx_load_opts opts = LoadOptions();

    pulse::dependencies::Note(path);
    ufbx_error error;
    ufbx_scene* scene = ufbx_load_file_len(path.c_str(), path.size(), &opts, &error);
    return TakeScene(scene, error, out, mats, scale, err, morphSource, filter, animOnly);
}

bool LoadFbxSourceMemory(const std::string& bytes, Source& out, MaterialTable& mats, float scale,
                         std::string* err, bool morphSource, MeshFilter* filter, bool animOnly) {
    const ufbx_load_opts opts = LoadOptions();

    ufbx_error error;
    ufbx_scene* scene = ufbx_load_memory(bytes.data(), bytes.size(), &opts, &error);
    return TakeScene(scene, error, out, mats, scale, err, morphSource, filter, animOnly);
}

} // namespace pulse::source
