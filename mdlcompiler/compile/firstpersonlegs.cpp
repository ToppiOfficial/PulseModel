// firstpersonlegs.cpp - the legs model of a finished one: the same model without the skin below its chest.

#include "compile/firstpersonlegs.h"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "compile/stages.h"

namespace pulse::compile {

int detail::FindNamedBone(const CompiledModel& model, const FirstPersonLegs& legs, const std::string& name, const char* what) {
    if (name.empty()) return -1;

    const int bone = model.FindBone(name.c_str());
    if (bone < 0)
        pulse::diag::WarnAt({}, legs.label + ": the " + what + " \"" + name
                                    + "\" is not a bone of the compiled model and is ignored");
    return bone;
}

namespace {

// A vertex is culled when the culled bones hold at least this much of it, a triangle when all its vertices are.
constexpr float kCulledWeight = 0.5f;

std::vector<char> MarkedBones(const CompiledModel& model, const FirstPersonLegs& legs, const std::vector<std::string>& names,
                              const char* what) {
    std::vector<char> marked(model.bones.size(), 0);
    for (const std::string& name : names) {
        const int bone = detail::FindNamedBone(model, legs, name, what);
        if (bone >= 0) marked[static_cast<size_t>(bone)] = 1;
    }
    return marked;
}

} // namespace

std::vector<char> detail::HeldJigglebones(const CompiledModel& model, const std::vector<char>& anchors) {
    std::vector<char> jiggles(model.bones.size(), 0), found(model.bones.size(), 0);
    for (const JiggleBone& bone : model.jigglebones)
        if (bone.bone >= 0) jiggles[static_cast<size_t>(bone.bone)] = 1;

    const auto parentOf = [&](int bone) { return model.bones[static_cast<size_t>(bone)].parent; };

    // Parents come first. A jigglebone that is also a helper hangs from bones the compile added above it, which stay too.
    for (size_t i = 0; i < model.bones.size(); ++i) {
        if (!jiggles[i]) continue;

        int above = parentOf(static_cast<int>(i));
        while (above >= 0 && model.bones[static_cast<size_t>(above)].alignToParent) above = parentOf(above);
        if (above < 0) continue;

        if (!anchors[static_cast<size_t>(above)] && !found[static_cast<size_t>(above)]) continue;

        for (int bone = static_cast<int>(i); bone != above; bone = parentOf(bone))
            found[static_cast<size_t>(bone)] = 1;
    }
    return found;
}

namespace {

// Per bone, whether its skin goes: it hangs from the chest and is no shoulder or held jigglebone, or it is a cull bone or
// hangs from one.
std::vector<char> CulledBones(const CompiledModel& model, const FirstPersonLegs& legs) {
    const int chest = detail::FindNamedBone(model, legs, legs.chest, "chest bone");
    const std::vector<char> shoulders = MarkedBones(model, legs, legs.shoulders, "shoulder bone");
    const std::vector<char> culls = MarkedBones(model, legs, legs.culls, "cull bone");

    std::vector<char> anchors = shoulders;
    if (chest >= 0) anchors[static_cast<size_t>(chest)] = 1;
    const std::vector<char> jiggles = detail::HeldJigglebones(model, anchors);

    std::vector<char> culled(model.bones.size(), 0);
    for (size_t i = 0; i < model.bones.size(); ++i) {
        bool belowChest = false, belowCull = false;
        for (int bone = static_cast<int>(i); bone >= 0; bone = model.bones[static_cast<size_t>(bone)].parent) {
            belowCull = belowCull || culls[static_cast<size_t>(bone)];
            belowChest = belowChest || (bone == chest && bone != static_cast<int>(i));
        }
        culled[i] = belowCull || (belowChest && !shoulders[i] && !jiggles[i]);
    }
    return culled;
}

bool IsCulled(const LodVertex& vertex, const std::vector<char>& culled) {
    float weight = 0.0f;
    for (int i = 0; i < vertex.boneweight.numbones; ++i)
        if (culled[static_cast<size_t>(vertex.boneweight.bone[i])]) weight += vertex.boneweight.weight[i];
    return weight >= kCulledWeight;
}

// The triangles each LOD keeps of a mesh, renumbered onto the vertices they still use. Those join `vertices`.
OutMesh CullMesh(const OutMesh& mesh, const Model& model, const std::vector<char>& gone, std::vector<LodVertex>& vertices) {
    OutMesh kept;
    kept.material = mesh.material;
    kept.vertexoffset = static_cast<int>(vertices.size());
    kept.lodFaces.resize(mesh.lodFaces.size());

    const auto isGone = [&](uint32_t vertex) { return gone[static_cast<size_t>(mesh.vertexoffset) + vertex] != 0; };
    std::vector<int> slot(static_cast<size_t>(mesh.numvertices), -1);
    for (size_t lod = 0; lod < mesh.lodFaces.size(); ++lod) {
        for (const source::SrcFace& face : mesh.lodFaces[lod]) {
            if (isGone(face.a) && isGone(face.b) && isGone(face.c)) continue;

            kept.lodFaces[lod].push_back(face);
            slot[face.a] = slot[face.b] = slot[face.c] = 0;
        }
    }

    for (size_t i = 0; i < slot.size(); ++i) {
        if (slot[i] < 0) continue;

        slot[i] = kept.numvertices++;
        vertices.push_back(model.vertices[static_cast<size_t>(mesh.vertexoffset) + i]);
    }
    for (auto& faces : kept.lodFaces) {
        for (source::SrcFace& face : faces) {
            face.a = static_cast<uint32_t>(slot[face.a]);
            face.b = static_cast<uint32_t>(slot[face.b]);
            face.c = static_cast<uint32_t>(slot[face.c]);
        }
    }
    return kept;
}

// A model left without a mesh stays as an empty choice, so the body groups keep their numbers.
void CullModel(Model& model, const std::vector<char>& culled) {
    std::vector<char> gone;
    gone.reserve(model.vertices.size());
    for (const LodVertex& vertex : model.vertices) gone.push_back(IsCulled(vertex, culled));

    std::vector<LodVertex> vertices;
    std::vector<OutMesh> meshes;
    for (const OutMesh& mesh : model.outMeshes) {
        OutMesh kept = CullMesh(mesh, model, gone, vertices);
        if (kept.numvertices > 0) meshes.push_back(std::move(kept));
    }
    model.vertices = std::move(vertices);
    model.outMeshes = std::move(meshes);
}

// The bones the legs keep: every bone that is not culled, and of the culled ones the base skeleton, which a definition, a
// bone merge or an IK chain names. Included animations name the IK chains by index, so the arms stay with the hands'
// chains. A culled jigglebone or helper goes unless a kept bone follows it.
std::vector<char> KeptBones(const CompiledModel& model, const std::vector<char>& culled) {
    std::vector<char> kept(model.bones.size(), 0);
    for (size_t i = 0; i < model.bones.size(); ++i) {
        const Bone& bone = model.bones[i];
        const bool procedural = (bone.flags & detail::BONE_ALWAYS_PROCEDURAL) != 0;
        const bool named = bone.bDontCollapse || (bone.flags & detail::BONE_USED_BY_BONE_MERGE) != 0;
        kept[i] = !culled[i] || bone.parent < 0 || (!procedural && named);
    }

    bool changed = false;
    const auto keep = [&](int bone) {
        if (bone < 0 || kept[static_cast<size_t>(bone)]) return;
        kept[static_cast<size_t>(bone)] = 1;
        changed = true;
    };
    const auto isKept = [&](int bone) { return bone >= 0 && kept[static_cast<size_t>(bone)]; };

    for (const IkChain& chain : model.ikchains)
        for (const IkChain::Link& link : chain.link) keep(link.bone);
    for (const Sequence& sequence : model.sequences) keep(sequence.rootDriverBone);
    for (const Anim& anim : model.anims) {
        for (const IkRule& rule : anim.ikrules) keep(rule.bone);
        for (const LocalHierarchy& hierarchy : anim.localhierarchy) {
            keep(hierarchy.bone);
            keep(hierarchy.newparent);
        }
    }
    if (model.illumpositionattachment > 0)
        keep(model.attachments[static_cast<size_t>(model.illumpositionattachment) - 1].bone);

    // What a kept bone hangs from or follows stays with it.
    do {
        changed = false;
        for (size_t i = 0; i < model.bones.size(); ++i)
            if (kept[i]) keep(model.bones[i].parent);
        for (const ProceduralBone& bone : model.proceduralbones)
            if (isKept(bone.helper)) keep(bone.driver);
        for (const AimAtBone& bone : model.aimatbones) {
            if (!isKept(bone.bone)) continue;

            keep(bone.parent);
            keep(bone.aimBone);
            if (bone.aimAttach >= 0) keep(model.attachments[static_cast<size_t>(bone.aimAttach)].bone);
        }
    } while (changed);
    return kept;
}

// `values` holds one entry per bone, or none.
template <class T>
void KeepEntries(std::vector<T>& values, const std::vector<char>& kept) {
    if (values.size() != kept.size()) return;

    size_t next = 0;
    for (size_t i = 0; i < kept.size(); ++i)
        if (kept[i] && next++ != i) values[next - 1] = std::move(values[i]);
    values.erase(values.begin() + static_cast<std::ptrdiff_t>(next), values.end());
}

void RemoveProceduralBones(CompiledModel& model, const std::vector<char>& kept) {
    const auto isGone = [&](int bone) { return bone >= 0 && !kept[static_cast<size_t>(bone)]; };
    std::erase_if(model.jigglebones, [&](const JiggleBone& bone) { return isGone(bone.bone); });
    std::erase_if(model.proceduralbones, [&](const ProceduralBone& bone) { return isGone(bone.helper); });
    std::erase_if(model.aimatbones, [&](const AimAtBone& bone) { return isGone(bone.bone); });
}

} // namespace

void detail::RenumberBones(CompiledModel& model, const std::vector<int>& place) {
    const auto move = [&](int& bone) {
        if (bone >= 0) bone = place[static_cast<size_t>(bone)];
    };

    for (Bone& bone : model.bones) move(bone.parent);
    for (Attachment& attachment : model.attachments) move(attachment.bone);
    for (JiggleBone& bone : model.jigglebones) move(bone.bone);
    for (ProceduralBone& bone : model.proceduralbones) {
        move(bone.helper);
        move(bone.driver);
    }
    for (AimAtBone& bone : model.aimatbones) {
        move(bone.bone);
        move(bone.parent);
        move(bone.aimBone);
    }
    for (IkChain& chain : model.ikchains)
        for (IkChain::Link& link : chain.link) move(link.bone);

    for (Anim& anim : model.anims) {
        for (IkRule& rule : anim.ikrules) move(rule.bone);
        for (LocalHierarchy& hierarchy : anim.localhierarchy) {
            move(hierarchy.bone);
            move(hierarchy.newparent);
        }
    }
    for (Sequence& sequence : model.sequences) move(sequence.rootDriverBone);
}

namespace {

// Takes the bones out of the table and everything that is stored per bone. Skin at the edge of the cut that a removed bone
// still moves goes to the nearest bone above it that stays.
void RemoveBones(CompiledModel& model, const std::vector<char>& kept) {
    std::vector<int> place(kept.size(), -1);
    int count = 0;
    for (size_t i = 0; i < kept.size(); ++i) {
        const int parent = model.bones[i].parent;
        place[i] = kept[i] ? count++ : place[static_cast<size_t>(parent)];
    }

    for (Model& part : model.models) {
        for (LodVertex& vertex : part.vertices) {
            source::SrcBoneWeight& weights = vertex.boneweight;
            bool merged = false;
            for (int i = 0; i < weights.numbones; ++i) {
                merged = merged || !kept[static_cast<size_t>(weights.bone[i])];
                weights.bone[i] = place[static_cast<size_t>(weights.bone[i])];
            }
            if (!merged) continue;

            detail::CollapseBoneWeights(weights);
            detail::SortBoneWeightByWeight(weights);
        }
    }

    detail::RenumberBones(model, place);
    KeepEntries(model.bones, kept);
    for (Anim& anim : model.anims) {
        KeepEntries(anim.weight, kept);
        KeepEntries(anim.posweight, kept);
        for (auto& frame : anim.sanim) KeepEntries(frame, kept);
        for (auto& section : anim.anim) KeepEntries(section, kept);
    }
    for (Sequence& sequence : model.sequences) KeepEntries(sequence.weight, kept);
}

// Drops the attachments on culled bones. One the lighting origin or an aim-at bone reads stays, as both name it by index.
void CullAttachments(CompiledModel& model, const std::vector<char>& culled) {
    const auto isRead = [&](int index) {
        return index + 1 == model.illumpositionattachment
            || std::ranges::any_of(model.aimatbones, [&](const AimAtBone& bone) { return bone.aimAttach == index; });
    };

    std::vector<int> place;
    std::vector<Attachment> kept;
    for (size_t i = 0; i < model.attachments.size(); ++i) {
        Attachment& attachment = model.attachments[i];
        const bool goes = attachment.bone >= 0 && culled[static_cast<size_t>(attachment.bone)] && !isRead(static_cast<int>(i));
        place.push_back(goes ? -1 : static_cast<int>(kept.size()));
        if (!goes) kept.push_back(std::move(attachment));
    }
    model.attachments = std::move(kept);

    if (model.illumpositionattachment > 0)
        model.illumpositionattachment = place[static_cast<size_t>(model.illumpositionattachment) - 1] + 1;
    for (AimAtBone& bone : model.aimatbones)
        if (bone.aimAttach >= 0) bone.aimAttach = place[static_cast<size_t>(bone.aimAttach)];
}

void RemoveFace(CompiledModel& model) {
    model.eyeballs.clear();
    model.mouths.clear();
    model.flexdescs.clear();
    model.flexcontrollers.clear();
    model.flexrules.clear();
    model.flexkeys.clear();
    model.flexControllerRemaps.clear();
    model.boneflexdrivers.clear();
}

// The sets stay, empty: the engine reads the first one without checking that the model has any.
void RemoveHitboxes(CompiledModel& model) {
    for (HitboxSet& set : model.hitboxsets) set.hitboxes.clear();
    model.gflags &= ~detail::STUDIOHDR_FLAGS_AUTOGENERATED_HITBOX;
}

// The player always sees the legs up close, so only the root LOD is left.
void RemoveLods(CompiledModel& model) {
    if (model.scriptLods.size() > 1) model.scriptLods.resize(1);
    model.numAllowedRootLods = 0;
    model.gflags &= ~(detail::STUDIOHDR_FLAGS_HASSHADOWLOD | detail::STUDIOHDR_FLAGS_USE_SHADOWLOD_MATERIALS);

    for (Model& part : model.models) {
        if (part.lodSources.size() > 1) part.lodSources.resize(1);
        for (OutMesh& mesh : part.outMeshes)
            if (mesh.lodFaces.size() > 1) mesh.lodFaces.resize(1);
        for (LodVertex& vertex : part.vertices) vertex.lodFlag = 1;
    }
}

// The bounds of the collision hulls stay, as the bounding box of the full model takes them in.
void RemovePhysics(CompiledModel& model) {
    model.physSolids.clear();
    for (Bone& bone : model.bones) bone.physicsbone = 0;
}

} // namespace

bool SameModelName(const std::string& a, const std::string& b) {
    const auto plain = [](const std::string& name) {
        std::string path;
        for (const char ch : name) {
            const char next = ch == '\\' ? '/' : static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            if (next == '/' && (path.empty() || path.back() == '/')) continue;
            path.push_back(next);
        }
        if (path.ends_with(".mdl")) path.resize(path.size() - 4);
        return path;
    };
    return plain(a) == plain(b);
}

CompiledModel MakeFirstPersonLegs(const CompiledModel& model, const CompileInput& input, const FirstPersonLegs& legs) {
    CompiledModel out = model;
    out.outname = legs.outname;

    RemoveLods(out);
    std::vector<char> culled = CulledBones(model, legs);
    for (Model& part : out.models) CullModel(part, culled);

    RemoveFace(out);
    RemoveHitboxes(out);
    RemovePhysics(out);
    detail::HoldTorsoStill(out, input, legs, culled);

    const std::vector<char> kept = KeptBones(out, culled);
    RemoveProceduralBones(out, kept);
    CullAttachments(out, culled);
    RemoveBones(out, kept);

    const auto drawn = [](const CompiledModel& from) {
        return std::ranges::any_of(from.models, [](const Model& part) { return !part.vertices.empty(); });
    };
    if (drawn(model) && !drawn(out)) pulse::diag::WarnAt({}, legs.label + ": every triangle is culled, so the model is empty");
    return out;
}

} // namespace pulse::compile
