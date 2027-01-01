// mdlasmload.cpp - see mdlasmload.h.
//
// One pass per document category, in the order the commands depend on each other: scale is baked
// into a source as it loads, $collapsematerial must precede that load, $renamematerial follows it
// and attachments finish last (FinishScript). A new node is one decoder, one pass and one table row.

#include "mdlasm/mdlasmload.h"
#include "mdlasm/mdlasmprefab.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <set>
#include <utility>

#include "common/dependencies.h"
#include "common/diagnostic.h"
#include "mdlasm/mdlasmanim.h"
#include "mdlasm/mdlasmcheck.h"
#include "mdlasm/mdlasmdoc.h"
#include "mdlasm/mdlasmflex.h"
#include "pathcompat.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader {
namespace {

using namespace detail;
namespace md = pulse::mdlasm;

constexpr const char* kPrefix = "mdlasm:";

// What a pass works with: the document, the loader state and the labels diagnostics use.
struct Load {
    ScriptState& c;
    const md::Document& d;

    // Registers a node so a failure names it; the returned value is the "line" every Apply takes.
    int Node(const std::string& label) {
        c.nodeLabels.push_back(label);
        return static_cast<int>(c.nodeLabels.size()) - 1;
    }

    // A warning that names the node it came from.
    void Warn(int line, const std::string& text) {
        const std::string& label = c.nodeLabels[static_cast<size_t>(line)];
        pulse::diag::WarnAt({}, label.empty() ? text : label + ": " + text);
    }
};

using Pass = bool (*)(Load&);

// The turn a twist trigger appends to the driver and helper about their own axes.
// Converts through double like DegToRad.
pm::Quaternion TwistRotation(md::TwistAxis axis, float degrees) {
    const float half = static_cast<float>(degrees * 3.14159265358979323846 / 180.0) * 0.5f, s = std::sin(half);
    return {axis == md::TwistAxis::X ? s : 0.0f, axis == md::TwistAxis::Y ? s : 0.0f,
            axis == md::TwistAxis::Z ? s : 0.0f, std::cos(half)};
}

// Position plus (pitch, yaw, roll) degrees as the bind-pose matrix $definebone reads.
pm::matrix3x4 Sextet(const pm::Vector3& origin, const pm::Vector3& angles) {
    pm::matrix3x4 out;
    pm::AngleMatrixDeg(angles, out);
    out.m[0][3] = origin.x;
    out.m[1][3] = origin.y;
    out.m[2][3] = origin.z;
    return out;
}

std::string Quoted(const std::string& name) { return "'" + name + "'"; }

// The name a command refers to an embedded source by: `uid` is the one the node references, which differs from the
// source's own for a source a prefab file holds. It keeps the original extension.
std::string VirtualName(md::Uid uid, const md::SourceFile& source) {
    std::string file = pulse::FilePath(source.path).filename().string();
    const std::string extension = pulse::FilePath(file).extension().string();
    if (extension.empty() || (_stricmp(extension.c_str(), ".dmx") != 0 && _stricmp(extension.c_str(), ".smd") != 0 &&
                              _stricmp(extension.c_str(), ".fbx") != 0))
        file += ".dmx";
    return std::string(kPrefix) + std::to_string(uid) + "/" + file;
}

// ---------------------------------------------------------------------------
// Model Definition and Render Definition
// ---------------------------------------------------------------------------

bool Definition(Load& l) {
    ScriptState& c = l.c;
    const md::ModelDefinition& def = l.d.definition;
    const int line = l.Node("Model Definition");

    if (!ApplyModelName(c, line, def.name))
        return false;

    if (!def.surfaceProp.empty())
        c.in.surfaceprop = def.surfaceProp;
    c.in.contents = def.contents;
    c.in.scale = def.scale;
    c.in.adjust = def.origin;
    c.in.archetype = def.archetype;
    c.in.fitBoneWeightPoses = def.weightFitPoses;
    c.in.boneCullType = def.boneCullMethod;
    c.in.primaryRootBone = def.rootBone;

    // Auto leaves the rotation to the DMX up axis, like a script with no rotation command.
    constexpr float quarter = pm::kPiF / 2.0f;
    pm::RadianEuler up{0.0f, 0.0f, quarter};
    switch (def.rotationMode) {
    case md::RotationMode::Auto:
        break;
    case md::RotationMode::Angles:
        c.in.rotation = {def.angles.x * pm::kDeg2Rad, def.angles.y * pm::kDeg2Rad,
                         (def.angles.z + 90.0f) * pm::kDeg2Rad};
        c.in.rotationSet = true;
        break;
    case md::RotationMode::UpX: up.y = quarter; break;
    case md::RotationMode::UpNegX: up.y = -quarter; break;
    case md::RotationMode::UpY: up.x = quarter; break;
    case md::RotationMode::UpNegY: up.x = -quarter; break;
    case md::RotationMode::UpZ: break;
    }
    if (def.rotationMode != md::RotationMode::Auto && def.rotationMode != md::RotationMode::Angles) {
        c.in.rotation = up;
        c.in.rotationSet = true;
    }

    if (const auto* box = l.d.activeDefinitionNode(md::DefinitionNode::BoundingBox)) {
        c.in.bbox[0] = box->box[0];
        c.in.bbox[1] = box->box[1];
        c.in.bboxSet = true;
    }
    if (const auto* box = l.d.activeDefinitionNode(md::DefinitionNode::ViewBox)) {
        c.in.cbox[0] = box->box[0];
        c.in.cbox[1] = box->box[1];
        c.in.cboxSet = true;
    }
    const auto* lighting = l.d.activeDefinitionNode(md::DefinitionNode::LightingOrigin);
    if (lighting) {
        const pm::Vector3& illum = lighting->illum;
        const pm::Vector3 scaled{illum.x * def.scale, illum.y * def.scale, illum.z * def.scale};
        if (!ApplyIllumPosition(c, line, scaled, lighting->illumBone))
            return false;
    }

    // The eye position is already in model axes; the compile stage applies $scale. A deflection of 30
    // is the engine's own default, which a script leaves unwritten.
    c.in.eyeposition = def.eyePosition;
    c.in.eyepositionAutoHeight = def.eyeAutoHeight;
    if (def.eyeMaxDeflection != 30.0f)
        c.in.maxEyeDeflection = std::cos(def.eyeMaxDeflection * pm::kDeg2Rad);
    c.in.forcePhonemeCrossfade = def.forcePhonemeCrossfade;
    return true;
}

bool RenderDefinition(Load& l) {
    const auto* node = l.d.activeDefinitionNode(md::DefinitionNode::Render);
    if (!node)
        return true;

    const md::RenderDefinition& render = node->render;

    ScriptState& c = l.c;
    c.in.renderPass = static_cast<int>(render.pass);
    c.in.ambientBoost = render.ambientBoost;
    c.in.doNotCastShadows = render.doNotCastShadows;
    c.in.castTextureShadows = render.castTextureShadows;
    c.in.noForcedFade = render.noForcedFade;
    if (render.constantDirectionalLight) {
        c.in.constDirLight = true;
        c.in.constDirLightDot = static_cast<uint8_t>(render.directionalLightScale * 255.0f);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Materials
// ---------------------------------------------------------------------------

bool MaterialDirectories(Load& l) {
    for (const md::MaterialPath& directory : l.d.materials.directories)
        if (directory.enabled) l.c.in.cdmaterials.push_back(directory.path);
    return true;
}

// `path` without the extension of its file name.
std::string WithoutExtension(const std::string& path) {
    const size_t dot = path.find_last_of('.');
    const size_t slash = path.find_last_of("/\\");
    if (dot != std::string::npos && (slash == std::string::npos || dot > slash)) return path.substr(0, dot);
    return path;
}

// As attachments.cpp MaterialNameMatches: the stored name's base name against `name` without its extension.
bool MaterialBaseMatches(const std::string& stored, const std::string& name) {
    const size_t slash = stored.find_last_of("/\\");
    const std::string base = slash == std::string::npos ? stored : stored.substr(slash + 1);
    return _stricmp(base.c_str(), WithoutExtension(name).c_str()) == 0;
}

// A material path in one spelling: lowercase, forward slashes, no stray ones.
std::string PlainMaterialPath(const std::string& path) {
    std::string plain;
    for (const char ch : path) {
        const bool separator = ch == '/' || ch == '\\';
        if (separator && (plain.empty() || plain.back() == '/')) continue;

        plain.push_back(separator ? '/' : static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }
    return plain;
}

// Joins each renamed texture with the material it now names: one the model had, else the first renamed to it. A path
// under the first search path and the name without it are one material, since the engine looks there first.
// Returns the new material of each old one, empty when nothing joins.
std::vector<int> JoinRenamedMaterials(source::MaterialTable& mats, const std::vector<char>& renamed,
                                      const std::vector<std::string>& searchPaths) {
    std::string folder = searchPaths.empty() ? std::string() : PlainMaterialPath(searchPaths.front());
    if (!folder.empty() && folder.back() != '/') folder.push_back('/');

    std::vector<std::string> names;
    for (const auto& texture : mats.textures) {
        const std::string name = PlainMaterialPath(texture.name);
        const bool inFolder = !folder.empty() && name.compare(0, folder.size(), folder) == 0;
        names.push_back(inFolder ? name.substr(folder.size()) : name);
    }

    bool joins = false;
    std::vector<size_t> owner(names.size());
    for (size_t i = 0; i < names.size(); ++i) {
        owner[i] = i;
        if (!renamed[i]) continue;

        for (size_t other = 0; other < names.size(); ++other) {
            if (other == i || names[other] != names[i]) continue;
            if (!renamed[other]) {
                owner[i] = other;
                break;
            }
            if (other < i && owner[i] == i) owner[i] = other;
        }
        joins = joins || owner[i] != i;
    }
    if (!joins) return {};

    std::vector<int> place(names.size(), -1);
    std::vector<source::MaterialTable::Texture> kept;
    for (size_t i = 0; i < names.size(); ++i) {
        if (owner[i] != i) continue;

        place[i] = static_cast<int>(kept.size());
        kept.push_back(mats.textures[i]);
        kept.back().material = -1;
    }
    mats.textures = std::move(kept);

    const std::vector<int> used = std::exchange(mats.materialToTexture, {});
    std::vector<int> remap;
    for (const int texture : used) remap.push_back(mats.UseTextureAsMaterial(place[owner[texture]]));
    return remap;
}

// Replace Material, after every source has loaded: a rule renames every texture whose base name is its material, and
// one renamed to a material the model has joins it. A node's rules all match the names it found, so a later rule
// never matches another's replacement. Studio's replaceMaterials runs the same rules.
bool MaterialReplaces(Load& l) {
    auto& textures = l.c.in.mats.textures;
    std::vector<char> renamed(textures.size(), 0);
    for (const md::MaterialReplace& node : l.d.materials.replaces) {
        if (!node.enabled) continue;

        const int line = l.Node("Material Markup: Replace Material");
        std::vector<std::string> before;
        before.reserve(textures.size());
        for (const auto& texture : textures) before.push_back(texture.name);

        for (const md::MaterialRule& rule : node.replacements) {
            if (!rule.complete()) continue;

            bool found = false;
            for (size_t i = 0; i < before.size(); ++i) {
                if (!MaterialBaseMatches(before[i], rule.from)) continue;

                textures[i].name = WithoutExtension(rule.to);
                renamed[i] = 1;
                found = true;
            }
            if (!found)
                return l.c.Fail(line, "Replace Material: " + Quoted(rule.from) + " is not a material of this model");
        }
    }

    const std::vector<int> remap = JoinRenamedMaterials(l.c.in.mats, renamed, l.c.in.cdmaterials);
    if (remap.empty()) return true;

    // A collision source indexes a table of its own.
    for (const auto& source : l.c.in.sources) {
        if (source->kind == source::LoadKind::Collision || source->vertex.empty()) continue;
        source::RemapMaterials(*source, remap);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Bones
// ---------------------------------------------------------------------------

bool BoneDefinitions(Load& l) {
    ScriptState& c = l.c;

    // A .mdlasm realigns only through its skeleton edits, and Always Collapse also takes a defined bone.
    c.in.realignIkChains = false;
    c.in.alwaysCollapseDefined = true;
    c.in.definedParentsInAnyOrder = true;
    c.in.warnAuthoring = true;

    // A nested definition follows its owner in the bone table.
    const auto order = l.d.definitionOrder();
    if (order.size() != l.d.bones.size())
        return c.Fail(l.Node("Bone Definition"), "definitions are nested in a loop");

    // The bones whose parent is already settled: a locked definition settles it at insert.
    const auto less = [](const std::string& a, const std::string& b) { return _stricmp(a.c_str(), b.c_str()) < 0; };
    std::set<std::string, decltype(less)> settled(less);
    for (const md::BoneDefinition* bone : order)
        if (bone->targetsBone() && !bone->bind.unlocked)
            settled.insert(bone->bone);

    for (const md::BoneDefinition* bone : order) {
        if (!bone->targetsBone()) continue;

        const int line = l.Node("Bone Definition: " + Quoted(bone->bone));
        if (!bone->poseSet)
            return c.Fail(line, "the pose is not set");

        cm::ImportBone ib;
        ib.name = bone->bone;
        ib.parent = l.d.definedParent(*bone);
        ib.bUnlocked = bone->bind.unlocked;
        ib.rawLocal = Sextet(bone->bind.origin, bone->bind.angles);

        // An unlocked definition leaves a source bone alone at insert, so its parent is forced afterwards.
        if (ib.bUnlocked && settled.insert(ib.name).second)
            c.in.forcedHierarchy.push_back({ib.name, ib.parent, true});

        if (!ApplyDefineBone(c, line, std::move(ib)))
            return false;
    }
    return true;
}

// $bonemerge and $alwayscollapse, one node each.
bool BoneFlags(Load& l) {
    for (const md::BoneFlagNode& node : l.d.boneFlags) {
        if (!node.targetsBone()) continue;

        if (node.kind == md::BoneFlag::BoneMerge)
            FindOrAddMarkup(l.c, node.bone).isBonemerge = true;
        else
            l.c.in.alwaysCollapse.push_back(node.bone);
    }
    return true;
}

// The Bone Contents nodes in list order; a later node on the same bone replaces the word like
// $jointcontents. ApplyJointContents resolves them once the bone table is final.
bool BoneContents(Load& l) {
    auto& list = l.c.in.jointContents;
    for (const md::BoneContentsNode& node : l.d.boneContents) {
        if (!node.targetsBone()) continue;

        const auto same = std::ranges::find_if(list, [&](const auto& entry) {
            return _stricmp(entry.first.c_str(), node.bone.c_str()) == 0;
        });
        if (same != list.end())
            same->second = node.contents;
        else
            list.emplace_back(node.bone, node.contents);
    }
    return true;
}

// ---------------------------------------------------------------------------
// Render meshes and model groups
// ---------------------------------------------------------------------------

// The stream requests the enabled $meshedit blocks make of the loader, as ParseEditMesh records them.
void RequestStreams(source::MeshFilter& filter, const std::vector<std::vector<source::EditMeshOperation>>& blocks) {
    filter.keepMeshIdentity = false;
    filter.selectMeshStreams = false;
    filter.editStreams.clear();

    const auto request = [&filter](const std::string& name, source::EditStreamKind kind, int component) {
        for (const auto& stream : filter.editStreams)
            if (stream.kind == kind && stream.component == component &&
                _stricmp(stream.name.c_str(), name.c_str()) == 0)
                return;

        filter.editStreams.push_back({name, component, false, kind});
    };

    using source::EditStreamKind;
    using source::MeshOperation;
    for (const auto& block : blocks) {
        for (const auto& op : block) {
            switch (op.kind) {
            case MeshOperation::SelectMeshByStream:
                filter.selectMeshStreams = true;
                [[fallthrough]];
            case MeshOperation::SelectMesh:
                filter.keepMeshIdentity = true;
                break;
            case MeshOperation::SelectStream:
                request(op.name, op.channel < 0 ? EditStreamKind::Float : EditStreamKind::Channel, op.channel);
                break;
            case MeshOperation::SwitchUV:
                request(op.name, EditStreamKind::UV, 0);
                request(op.name, EditStreamKind::UV, 1);
                break;
            case MeshOperation::Inflate:
                if (!op.directionStream.empty())
                    for (int component = 0; component < 3; ++component)
                        request(op.directionStream, EditStreamKind::Channel, component);
                if (!op.weightStream.empty())
                    request(op.weightStream,
                            op.weightChannel < 0 ? EditStreamKind::Float : EditStreamKind::Channel,
                            op.weightChannel);
                break;
            default:
                break;
            }
        }
    }
}

// A Meshes band edit: its block, the label its steps report under, and per step whether any edited mesh reached it.
struct BandEdit {
    const md::MeshEditNode* node = nullptr;
    int line = 0;
    std::vector<char> reached;
};

// `scale` is the model $scale, which the sizes of the steps are stored without.
void AppendBlock(MeshEdit& edit, const md::MeshEditBlock& block, float scale, int line, std::vector<char>* reach) {
    if (block.skeleton) {
        auto& dst = edit.skeletonBlocks.emplace_back();
        for (const auto& op : block.skeletonOperations) {
            if (!op.enabled) continue;
            source::EditSkeletonOperation copy = op;
            source::ScaleEdit(copy, scale);
            copy.line = line;
            dst.push_back(std::move(copy));
        }
        edit.editOrder.emplace_back(true, edit.skeletonBlocks.size() - 1);
    } else {
        auto& dst = edit.editBlocks.emplace_back();
        for (const auto& op : block.operations) {
            if (!op.enabled) continue;
            source::EditMeshOperation copy = op;
            source::ScaleEdit(copy, scale);
            copy.line = line;
            dst.push_back(std::move(copy));
        }
        edit.editOrder.emplace_back(false, edit.editBlocks.size() - 1);
        edit.sharedEditBlocks.push_back(reach != nullptr);
        edit.startNoneEditBlocks.push_back(block.startNoneSelection);
    }
    edit.sharedReach.push_back(reach);
}

// The steps of the band edits that no edited mesh matched or found its target in, one warning each.
void WarnUnreached(Load& l, const std::vector<BandEdit>& edits) {
    for (const auto& edit : edits) {
        const auto& block = *edit.node;
        std::size_t active = 0;
        for (std::size_t i = 0; i < block.size(); ++i) {
            const bool enabled = block.skeleton ? block.skeletonOperations[i].enabled : block.operations[i].enabled;
            if (!enabled) continue;

            const bool reached = active < edit.reached.size() && edit.reached[active];
            ++active;
            if (reached) continue;

            const bool quiet = block.ignoreSelectWarn ||
                (block.skeleton ? block.skeletonOperations[i].ignoreSelectWarn : block.operations[i].ignoreSelectWarn);
            const auto text = block.skeleton ? source::EditSkeletonMissWarning(block.skeletonOperations[i])
                                             : source::EditMeshMissWarning(block.operations[i]);
            if (!quiet && !text.empty()) l.Warn(edit.line, text);
        }
    }
}

// Multiplies the model $scale for the loads in one scope.
struct ScopedScale {
    float& target;
    const float previous;

    ScopedScale(float& scale, float factor) : target(scale), previous(scale) { target *= factor; }
    ~ScopedScale() { target = previous; }
    ScopedScale(const ScopedScale&) = delete;
    ScopedScale& operator=(const ScopedScale&) = delete;
};

bool Meshes(Load& l) {
    ScriptState& c = l.c;

    // Each enabled band edit applies to the meshes listed before it, after their own blocks.
    const auto order = md::MeshOrder(l.d);
    std::vector<BandEdit> bandEdits;
    bandEdits.reserve(l.d.meshEdits.size());
    std::map<md::Uid, std::size_t> bandIndex;
    for (const md::Uid uid : order) {
        const md::MeshEditNode* node = l.d.findMeshEdit(uid);
        if (!node || !node->enabled) continue;

        const std::string kind = node->skeleton ? "Skeleton Stack Operation" : "Mesh Stack Operation";
        const int line = l.Node("Meshes: " + kind + (node->editorName.empty() ? "" : " " + Quoted(node->editorName)));
        bandIndex.emplace(uid, bandEdits.size());
        std::size_t activeCount = 0;
        if (node->skeleton) {
            for (const auto& op : node->skeletonOperations)
                if (op.enabled) ++activeCount;
        } else {
            for (const auto& op : node->operations)
                if (op.enabled) ++activeCount;
        }
        bandEdits.push_back({node, line, std::vector<char>(activeCount)});
    }

    for (const md::MeshEntry& entry : l.d.meshes) {
        if (!entry.enabled) continue;

        const md::RenderMeshEdit& source = entry.edit;
        const int line = l.Node("Meshes: " + Quoted(source.name));
        const md::SourceFile* file = l.d.findSource(entry.source);
        if (!file || !file->bytes)
            return c.Fail(line, file ? "the source has no data" : "the mesh has no source");
        if (c.rendermeshes.count(source.name))
            return c.Fail(line, "duplicate $rendermesh \"" + source.name + "\"");

        MeshEdit edit;
        edit.name = source.name;
        edit.filter = source.filter;
        edit.noMorph = source.effectiveNoMorph();
        edit.ignoreMorphNormals = source.effectiveIgnoreMorphNormals();
        edit.generateStereoSplit = source.effectiveGenerateStereoSplit();
        edit.stereoSplitRatio = source.effectiveStereoSplitRatio();
        if (edit.generateStereoSplit && (!std::isfinite(edit.stereoSplitRatio)
                                         || edit.stereoSplitRatio < 0.0f || edit.stereoSplitRatio > 1.0f))
            return c.Fail(line, "stereo split ratio must be between 0 and 1");
        int nextTag = 1;
        for (const md::MeshSimplifyNode& simplify : source.simplifies) {
            if (!simplify.enabled) continue;
            if (simplify.skeletalAware) edit.skeletalAwareDecimation = true;
            std::map<int, int> remap;
            for (const auto& [factor, tag] : simplify.decimates) {
                int effectiveTag = tag;
                if (tag >= 0) {
                    const auto [it, inserted] = remap.emplace(tag, nextTag);
                    if (inserted) ++nextTag;
                    effectiveTag = it->second;
                }
                edit.decimates.emplace_back(factor, effectiveTag);
            }
            for (const auto& tagEntry : simplify.tags) {
                const auto found = remap.find(tagEntry.tag);
                if (found != remap.end()) edit.filter.tags.push_back({tagEntry.name, found->second, false});
            }
        }
        for (const md::MeshEditBlock& block : source.editBlocks)
            if (block.enabled) AppendBlock(edit, block, c.in.scale, line, nullptr);

        const auto at = std::ranges::find(order, entry.uid);
        for (auto uid = at == order.end() ? order.end() : std::next(at); uid != order.end(); ++uid) {
            const auto found = bandIndex.find(*uid);
            if (found == bandIndex.end()) continue;

            auto& band = bandEdits[found->second];
            AppendBlock(edit, *band.node, c.in.scale, band.line, &band.reached);
        }
        RequestStreams(edit.filter, edit.editBlocks);

        if (!std::isfinite(entry.importScale) || entry.importScale <= 0.0f)
            return c.Fail(line, "import scale must be finite and greater than 0");

        const auto finite = [](const pm::Vector3& v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        };
        if (!finite(entry.importOrigin) || !finite(entry.importAngles))
            return c.Fail(line, "import origin and import angles must be finite");
        edit.importOrigin = {entry.importOrigin.x * c.in.scale, entry.importOrigin.y * c.in.scale,
                             entry.importOrigin.z * c.in.scale};
        edit.importAngles = entry.importAngles;

        const ScopedScale scale(c.in.scale, entry.importScale);
        if (!ApplyRenderMesh(c, line, source.name, VirtualName(entry.source, *file), edit))
            return false;
    }

    WarnUnreached(l, bandEdits);
    return true;
}

// Runs before a Model Group fuses its meshes and before the wrinkle scales, $setflex and stereo splits, so each copy
// is the whole morph. In list order: a later node can copy an earlier node's morph.
bool CloneMorphs(Load& l) {
    for (const md::CloneMorphNode& node : l.d.cloneMorphs) {
        if (!node.enabled || node.name.empty() || node.morph.empty()) continue;

        const int line = l.Node("Clone Morph: " + Quoted(node.name));
        bool found = false;
        for (const auto& [mesh, src] : l.c.rendermeshes) {
            const source::MorphClone result = source::CloneMorph(*src, node.morph, node.name);
            found |= result != source::MorphClone::NoMorph;
            if (result == source::MorphClone::NameTaken)
                l.Warn(line, "mesh " + Quoted(mesh) + " already has a morph with this name and keeps its own");
        }
        if (!found) l.Warn(line, "no mesh has the morph " + Quoted(node.morph) + ", so it is skipped");
    }
    return true;
}

// The Skeleton and Bone Markup Skeleton Edits; Compile runs them on every source after the Meshes edits.
bool SourceSkeletonEdits(Load& l) {
    for (const md::MeshEditNode* node : md::EverySourceEdits(l.d)) {
        if (!node->enabled) continue;

        const std::string band = node->band == md::EditBand::Skeleton ? "Skeleton" : "Bone Markup";
        const auto name = node->editorName.empty() ? std::string() : " " + Quoted(node->editorName);
        const int line = l.Node(band + ": Skeleton Stack Operation" + name);
        auto& edit = l.c.in.sourceSkeletonEdits.emplace_back();
        for (const auto& op : node->skeletonOperations) {
            if (!op.enabled) continue;
            source::EditSkeletonOperation copy = op;
            source::ScaleEdit(copy, l.c.in.scale);
            copy.line = line;
            edit.operations.push_back(std::move(copy));
        }
        edit.label = l.c.nodeLabels[static_cast<size_t>(line)];
    }
    return true;
}

bool Groups(Load& l) {
    ScriptState& c = l.c;
    for (const md::ModelGroup& group : l.d.groups) {
        if (!group.enabled) continue;

        const int line = l.Node("Model Group: " + Quoted(group.name));
        const std::string where = "$modelgroup \"" + group.name + "\"";
        cm::CompileInput::InBodyPart part;
        part.name = group.name;

        for (const md::ModelGroupChoice& choice : group.choices) {
            if (!choice.enabled) continue;
            std::vector<source::Source*> refs;
            std::vector<std::string> refNames;
            for (const md::Uid uid : choice.meshes) {
                const md::MeshEntry* mesh = l.d.findMesh(uid);
                if (!mesh) return c.Fail(line, where + ": a choice names a mesh that no longer exists");
                if (!mesh->enabled) {
                    l.Warn(line, "mesh \"" + mesh->edit.name + "\" is disabled and is skipped");
                    continue;
                }

                const auto loaded = c.rendermeshes.find(mesh->edit.name);
                if (loaded == c.rendermeshes.end())
                    return c.Fail(line, where + ": mesh \"" + mesh->edit.name + "\" was not loaded");
                refs.push_back(loaded->second);
                refNames.push_back(mesh->edit.name);
            }

            if (choice.meshes.empty()) {
                cm::CompileInput::InModel blank;
                blank.name = "blank";
                part.models.push_back(std::move(blank));
                continue;
            }
            if (!ApplyModelChoice(c, line, where, refs, refNames, {}, !choice.name.empty(), choice.name, part))
                return false;
        }
        c.in.bodyparts.push_back(std::move(part));
    }
    return true;
}

// $texturegroup: each enabled Texture Group node appends one skin family, as a $set block does, listing the
// replacements that change their material. Studio's textureSkinFamilies builds the same list.
bool TextureGroups(Load& l) {
    ScriptState& c = l.c;
    for (const md::TextureGroup& group : l.d.textureGroups) {
        if (!group.enabled) continue;

        const int line = l.Node("Texture Group: " + Quoted(group.name));
        std::vector<cm::CompileInput::SkinReplace> family;
        for (const md::MaterialRule& rule : group.replacements)
            if (rule.complete() && rule.to != rule.from) family.push_back({rule.from, rule.to});
        c.in.skinFamilies.push_back(std::move(family));

        // Include the base family in the limit.
        if (c.in.skinFamilies.size() + 1 > static_cast<size_t>(limits::kMaxSkinFamilies))
            return c.Fail(line, "too many $texturegroup skin families");
    }
    return true;
}

// ---------------------------------------------------------------------------
// Attachments, hitboxes and the face
// ---------------------------------------------------------------------------

// The origin stays as authored; the compile stage scales it when attachments finish.
bool Attachments(Load& l) {
    for (const md::Attachment& attachment : l.d.attachments) {
        if (!attachment.enabled) continue;

        if (attachment.declare) {
            const int line = l.Node("Declare Attachment: " + Quoted(attachment.name));
            if (attachment.name.empty()) return l.c.Fail(line, "a declare attachment needs a name");
            ApplyDeclareAttachment(l.c, attachment.name);
            continue;
        }

        const int line = l.Node("Attachment: " + Quoted(attachment.name));
        ScriptState::PendingAttachment a;
        a.name = attachment.name;
        a.bone = attachment.bone;
        a.origin = attachment.origin;
        a.hasAngles = attachment.anglesSet;
        if (attachment.anglesSet) a.anglesDeg = attachment.angles;
        if (attachment.rigid) a.type |= cm::kAttachIsRigid;
        if (attachment.absolute) a.type |= cm::kAttachIsAbsolute;
        if (attachment.worldAlign) a.flags |= cm::kAttachFlagWorldAlign;
        if (!ApplyAttachment(l.c, std::move(a)))
            return false;
    }
    return true;
}

// An enabled set is written even when empty: declaring any set turns automatic hitboxes off.
bool Hitboxes(Load& l) {
    for (const md::HitboxSet& set : l.d.hitboxSets) {
        if (!set.enabled) continue;

        const int line = l.Node("Hitbox Set: " + Quoted(set.name));
        cm::HitboxSet out;
        out.name = set.name;
        for (const md::Hitbox& box : set.boxes) {
            if (!box.enabled) continue;

            cm::HitBox hb;
            hb.bonename = box.bone;
            hb.group = box.group;
            hb.bmin = box.min;
            hb.bmax = box.max;
            hb.angOffset = box.angles;
            if (box.capsule) hb.capsuleRadius = box.radius;
            hb.name = box.name;
            if (!ApplyHbox(l.c, line, out, std::move(hb)))
                return false;
        }
        if (!ApplyHitboxSet(l.c, line, std::move(out)))
            return false;
    }
    return true;
}

// Eyeballs first: their order is the eyeball index an eyelid names.
bool Face(Load& l) {
    ScriptState& c = l.c;
    for (const md::Eyeball& eyeball : l.d.eyeballs) {
        if (!eyeball.enabled) continue;

        l.Node("Eyeball: " + Quoted(eyeball.name));
        FaceMarkup::Entry entry;
        entry.kind = FaceMarkup::Kind::Eyeball;
        entry.eyeball.name = eyeball.name;
        entry.eyeball.bonename = eyeball.bone;
        entry.eyeball.material = eyeball.material;
        entry.eyeball.origin = eyeball.origin;
        entry.eyeball.center = eyeball.center;
        entry.eyeball.diameter = eyeball.diameter;
        entry.eyeball.angle = eyeball.angle;
        entry.eyeball.pupilscale = eyeball.pupilScale;
        c.face.entries.push_back(std::move(entry));
    }

    // A lid on both eyes is two per-eye entries, named like the Flex Graph names its lid descs.
    for (const md::EyelidNode& lid : l.d.eyelids) {
        if (!lid.enabled || lid.name.empty() || !lid.authored()) continue;

        l.Node("Eyelid: " + Quoted(lid.name));
        const bool stereo = !lid.rightEye.empty() && !lid.leftEye.empty();
        for (const bool left : {false, true}) {
            const std::string& eyeball = left ? lid.leftEye : lid.rightEye;
            if (eyeball.empty()) continue;

            FaceMarkup::Entry entry;
            entry.kind = FaceMarkup::Kind::Eyelid;
            entry.eyelid.upper = lid.type == md::EyelidType::Upper;
            for (std::size_t i = 0; i < 3; ++i) {
                entry.eyelid.delta[i] = lid.poses[i].morph;
                entry.eyelid.target[i] = lid.poses[i].height * c.in.scale;
            }
            entry.eyelid.split = lid.split;
            entry.eyelid.eyeball = eyeball;
            entry.eyelid.basedesc = stereo ? lid.name + (left ? "_left" : "_right") : lid.name;
            c.face.entries.push_back(std::move(entry));
        }
    }
    return true;
}

// `$setflex` in list order; the bake itself is the .qc one (bindpose.cpp ApplyBindPoseBake).
bool SetFlexes(Load& l) {
    ScriptState& c = l.c;
    for (const md::SetFlexNode& node : l.d.setFlexes) {
        if (!node.enabled || node.morph.empty()) continue;

        const int line = l.Node("Set Flex: " + Quoted(node.morph));
        const bool found = std::ranges::any_of(c.in.sources, [&](const auto& source) {
            return std::ranges::any_of(source->morphs, [&](const source::SrcMorphAnim& morph) {
                return _stricmp(morph.name.c_str(), node.morph.c_str()) == 0 && !morph.vanims.empty();
            });
        });
        if (!found) {
            l.Warn(line, "names no morph of the model and is skipped");
            continue;
        }
        if (node.strength < 0.0f || node.strength > 1.0f)
            l.Warn(line, "strength is outside [0,1] and is clamped");

        cm::CompileInput::FixedFlex flex;
        flex.name = node.morph;
        flex.value = node.strength;
        flex.line = line;
        c.in.fixedFlexes.push_back(std::move(flex));
    }
    return true;
}

// A hand pose as a one-frame source: every stored bone a root, so frame 0 is where the bake puts it.
std::unique_ptr<source::Source> PosedSource(const md::SetBindPoseNode& node, float scale) {
    auto pose = std::make_unique<source::Source>();
    pose->filename = "Set Bind Pose";
    pose->kind = source::LoadKind::Animation;
    pose->numbones = static_cast<int>(node.bones.size());

    source::SourceAnim& anim = pose->anims.emplace_back();
    anim.name = "pose";
    std::vector<source::SrcBonePose>& frame = anim.frames.emplace_back();
    for (const md::BindPoseBone& bone : node.bones) {
        pose->localBone.emplace_back().name = bone.bone;

        const pm::Vector3 origin{bone.position.x * scale, bone.position.y * scale, bone.position.z * scale};
        source::SrcBonePose& posed = frame.emplace_back();
        pm::MatrixAngles(Sextet(origin, bone.angles), posed.rot, posed.pos);
    }
    return pose;
}

// `$setbindpose`; the bake itself is the .qc one (bindpose.cpp ApplyBindPoseBake). A hand pose is held apart from
// the loaded sources, so no other pass reads it.
bool SetBindPoses(Load& l) {
    ScriptState& c = l.c;
    bool enabled = false;
    for (const md::SetBindPoseNode& node : l.d.setBindPoses) {
        if (!node.enabled) continue;

        const int line = l.Node("Set Bind Pose");
        if (std::exchange(enabled, true))
            return c.Fail(line, "only one can be enabled");

        if (node.mode == md::BindPoseMode::Pose) {
            if (node.bones.empty()) {
                l.Warn(line, "has no posed bone and is skipped");
                continue;
            }
            c.in.bindPoseOwned = PosedSource(node, c.in.scale);
            c.in.bindPoseSource = c.in.bindPoseOwned.get();
        } else {
            if (!node.source) {
                l.Warn(line, "has no animation file and is skipped");
                continue;
            }
            const md::SourceFile* file = l.d.findSource(node.source);
            if (!file || !file->bytes)
                return c.Fail(line, "the animation source is missing");

            c.in.bindPoseSource = LoadAnimationSource(c, line, VirtualName(node.source, *file));
            if (!c.in.bindPoseSource)
                return false;
            c.in.bindPoseFrame = node.frame;
            c.in.bindPoseClip = node.clip;
        }
        c.in.bindPoseMeshOnly = node.meshOnly;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Bone markup: jigglebone, driverbone, driveraimat and ikchain
// ---------------------------------------------------------------------------

// Degrees to radians through a double, like the script reader.
float Radians(float degrees) { return static_cast<float>(degrees * 3.14159265358979323846 / 180.0); }

float Stiffness(float value) { return std::clamp(value, 0.0f, 1000.0f); }

cm::JiggleBone JiggleOf(const md::JiggleSettings& s, const std::string& bone) {
    cm::JiggleBone jb;
    jb.bonename = bone;
    jb.tipAxis = cm::TipAxis(s.tipAxis);

    // Both tip sections also set the length constraint, which allow_length_flex clears.
    if (s.style == md::JiggleStyle::Flexible) jb.flags |= cm::kJiggleIsFlexible | cm::kJiggleHasLengthConstraint;
    else if (s.style == md::JiggleStyle::Rigid) jb.flags |= cm::kJiggleIsRigid | cm::kJiggleHasLengthConstraint;

    if (s.style != md::JiggleStyle::None) {
        jb.length = s.length;
        jb.tipMass = s.tipMass;
    }

    if (s.style == md::JiggleStyle::Flexible) {
        jb.yawStiffness = Stiffness(s.yawStiffness);
        jb.yawDamping = Stiffness(s.yawDamping);
        jb.pitchStiffness = Stiffness(s.pitchStiffness);
        jb.pitchDamping = Stiffness(s.pitchDamping);
        if (s.lengthFlex) {
            jb.flags &= ~cm::kJiggleHasLengthConstraint;
            jb.alongStiffness = Stiffness(s.alongStiffness);
            jb.alongDamping = Stiffness(s.alongDamping);
        }
        if (s.angleConstraint) {
            jb.flags |= cm::kJiggleHasAngleConstraint;
            jb.angleLimit = Radians(s.angleLimit);
        }
        if (s.yawConstraint) {
            jb.flags |= cm::kJiggleHasYawConstraint;
            jb.minYaw = Radians(s.minYaw);
            jb.maxYaw = Radians(s.maxYaw);
            jb.yawFriction = s.yawFriction;
            jb.yawBounce = s.yawBounce;
        }
        if (s.pitchConstraint) {
            jb.flags |= cm::kJiggleHasPitchConstraint;
            jb.minPitch = Radians(s.minPitch);
            jb.maxPitch = Radians(s.maxPitch);
            jb.pitchFriction = s.pitchFriction;
            jb.pitchBounce = s.pitchBounce;
        }
    }

    if (s.base == md::JiggleBase::BaseSpring) {
        jb.flags |= cm::kJiggleHasBaseSpring;
        jb.baseStiffness = Stiffness(s.baseStiffness);
        jb.baseDamping = Stiffness(s.baseDamping);
        jb.baseMass = s.baseMass;
        if (s.baseLeftConstraint) {
            jb.baseMinLeft = s.baseMinLeft;
            jb.baseMaxLeft = s.baseMaxLeft;
            jb.baseLeftFriction = s.baseLeftFriction;
        }
        if (s.baseUpConstraint) {
            jb.baseMinUp = s.baseMinUp;
            jb.baseMaxUp = s.baseMaxUp;
            jb.baseUpFriction = s.baseUpFriction;
        }
        if (s.baseForwardConstraint) {
            jb.baseMinForward = s.baseMinForward;
            jb.baseMaxForward = s.baseMaxForward;
            jb.baseForwardFriction = s.baseForwardFriction;
        }
    } else if (s.base == md::JiggleBase::Boing) {
        // The 0.7071 literal is not cos(45 degrees), and the two differ in the .mdl bytes.
        jb.flags |= cm::kJiggleIsBoing;
        jb.boingImpactSpeed = s.boingImpactSpeed;
        jb.boingImpactAngle = s.boingImpactAngle == 45.0f ? 0.7071f : std::cos(Radians(s.boingImpactAngle));
        jb.boingDampingRate = s.boingDampingRate;
        jb.boingFrequency = s.boingFrequency;
        jb.boingAmplitude = s.boingAmplitude;
    }
    return jb;
}

bool BoneMarkups(Load& l) {
    ScriptState& c = l.c;
    for (const md::BoneMarkupNode& node : l.d.boneMarkups) {
        if (!node.targetsBone()) continue;

        const char* type = node.kind() == md::BoneMarkupKind::Jiggle ? "Jigglebone: "
                         : node.kind() == md::BoneMarkupKind::Procedural ? "Procedural Bone: "
                                                                         : "IK Chain: ";
        const int line = l.Node(type + Quoted(node.bone));
        bool ok = true;
        if (const auto* jiggle = std::get_if<md::JiggleSettings>(&node.value)) {
            ok = ApplyJiggleBone(c, line, JiggleOf(*jiggle, node.bone));
        } else if (const auto* procedural = std::get_if<md::ProceduralSettings>(&node.value)) {
            if (procedural->mode == md::ProceduralMode::Driver) {
                if (procedural->driver.empty()) {
                    l.Warn(line, "no driver bone, skipped");
                    continue;
                }
                if (std::ranges::none_of(procedural->triggers, &md::ProceduralTrigger::enabled))
                    return c.Fail(line, "$driverbone \"" + node.bone + "\": no enabled triggers");

                // `helper` -1 is the entry's own bone; each bone reads its own pose from every trigger.
                const auto build = [&](const std::string& name, float influenceOutput, int helper,
                                       cm::ProceduralBone& pb) {
                    pb.helpername = name;
                    pb.drivername = procedural->driver;
                    pb.chain = true;
                    pb.jiggleHelper = std::ranges::any_of(l.d.boneMarkups, [&](const md::BoneMarkupNode& other) {
                        return other.targetsBone() && other.kind() == md::BoneMarkupKind::Jiggle &&
                               _stricmp(other.bone.c_str(), name.c_str()) == 0;
                    });
                    if (procedural->influenceInput > 0.0f) pb.influenceInput = procedural->influenceInput;
                    if (influenceOutput >= 0.0f) pb.influenceOutput = influenceOutput;
                    pb.smartBlend = procedural->smartBlend;
                    pb.twistRange = procedural->twistRange * pm::kDeg2Rad;
                    int number = 0;
                    for (const md::ProceduralTrigger& trigger : procedural->triggers) {
                        ++number;
                        if (!trigger.enabled) continue;
                        // The fit never writes more triggers than the cap, so it reads no more poses either.
                        if (procedural->smartBlend && pb.triggers.size() >= size_t(pulse::limits::kMaxProceduralTriggers))
                            break;

                        // The base position joins the trigger position before the model scale.
                        const md::HelperPose helperPose = trigger.helperPose(helper);
                        const pm::Vector3 pos{procedural->basePosition.x + helperPose.position.x,
                                              procedural->basePosition.y + helperPose.position.y,
                                              procedural->basePosition.z + helperPose.position.z};
                        // Smart Blend replaces the tolerance and does not twist, so each trigger is one target pose.
                        const float tolerance = procedural->smartBlend ? 1.0f : trigger.tolerance;
                        if (!AddTrigger(c, line, pb, tolerance, trigger.driverAngles, helperPose.angles, pos,
                                        !procedural->local, false))
                            return false;
                        pb.triggers.back().number = number;
                        if (trigger.kind != md::TriggerKind::Twist || procedural->smartBlend) continue;

                        for (const float sign : {1.0f, -1.0f}) {
                            if (!AddTrigger(c, line, pb, trigger.tolerance, trigger.driverAngles, helperPose.angles, pos,
                                            !procedural->local, false))
                                return false;

                            auto& twisted = pb.triggers.back();
                            const float helperSign = trigger.invertHelperTwist ? -sign : sign;
                            const pm::Quaternion turn = TwistRotation(trigger.twistAxis, sign * trigger.twistAngle);
                            const pm::Quaternion helperTurn =
                                TwistRotation(trigger.helperTwistAxis, helperSign * trigger.twistAngle);
                            const pm::Quaternion pose = twisted.trigger, turnedHelper = twisted.quat;
                            pm::QuaternionMult(pose, turn, twisted.trigger);
                            if (trigger.twistHelpers) pm::QuaternionMult(turnedHelper, helperTurn, twisted.quat);
                        }
                    }
                    return true;
                };

                // The entry's bone, then each additional bone with its own pose and influence out.
                cm::ProceduralBone pb;
                if (!build(node.bone, procedural->influenceOutput, -1, pb)) return false;
                ok = ApplyProceduralBone(c, line, std::move(pb));
                for (size_t i = 0; ok && i < procedural->helpers.size(); ++i) {
                    const md::ProceduralHelper& helper = procedural->helpers[i];
                    if (helper.bone.empty()) continue;

                    cm::ProceduralBone extra;
                    if (!build(helper.bone, helper.influenceOutput, int(i), extra)) return false;
                    ok = ApplyProceduralBone(c, line, std::move(extra));
                }
            } else {
                if (procedural->target.empty()) {
                    l.Warn(line, "no aim target, skipped");
                    continue;
                }
                cm::AimAtBone ab;
                ab.autobasepos = true;
                ab.bonename = node.bone;
                ab.aimname = procedural->target;
                ab.upvector = procedural->up;
                ab.aimvector = procedural->aim;
                pm::VectorNormalize(ab.upvector);
                pm::VectorNormalize(ab.aimvector);
                ok = ApplyAimAtBone(c, line, std::move(ab));
            }
        } else if (const auto* ik = std::get_if<md::IkSettings>(&node.value)) {
            if (ik->chain.empty())
                return c.Fail(line, "$ikchain: the chain needs a name");
            const bool duplicate = std::ranges::any_of(c.in.ikchains, [&](const cm::IkChain& chain) {
                return _stricmp(chain.name.c_str(), ik->chain.c_str()) == 0;
            });
            if (duplicate) {
                l.Warn(line, "duplicate ikchain \"" + ik->chain + "\" ignored");
                continue;
            }

            cm::IkChain chain;
            chain.name = ik->chain;
            chain.bonename = node.bone;
            chain.link[0].kneeDir = ik->knee;
            chain.height = ik->height;
            chain.radius = ik->pad / 2.0f;
            chain.floor = ik->floor;
            chain.center = ik->center;
            ok = ApplyIkChain(c, line, std::move(chain));
            if (ok && ik->autoplayLock) {
                cm::IkLock lock;
                lock.name = ik->chain;
                lock.flPosWeight = ik->lockPosition;
                lock.flLocalQWeight = ik->lockRotation;
                ok = ApplyIkAutoplayLock(c, line, std::move(lock));
            }
        }
        if (!ok)
            return false;
    }
    return true;
}

// The place among the enabled Jigglebone Chain Optimize nodes of the one that holds a node, as JiggleChainOptimizers
// numbers them; -1 without one.
int OptimizerOf(const md::Document& document, md::Uid node) {
    int index = 0;
    for (const md::JiggleChainOptimize& optimizer : document.jiggleChainOptimizers) {
        if (!optimizer.enabled) continue;
        if (std::ranges::find(optimizer.members, node) != optimizer.members.end()) return index;
        ++index;
    }
    return -1;
}

// The compile turns each enabled node into jigglebones once the skeleton is known (softchain.h).
bool SoftChains(Load& l) {
    for (const md::SoftChainNode& node : l.d.softChains) {
        if (!node.enabled) continue;
        const std::vector<std::string> roots = node.roots();
        if (roots.empty()) {
            l.Warn(l.Node("Jigglebone Chain"), "no root bone, skipped");
            continue;
        }

        const int line = l.Node("Jigglebone Chain: " + Quoted(roots.front()));
        if (node.multiple && roots.size() <= node.moreRoots.size())
            l.Warn(line, "a root bone is not set, so it is left out");
        if (node.pull < 0.0f || node.pull > 1.0f) return l.c.Fail(line, "Pull must be from 0 to 1");
        if (node.spring < 0.0f || node.spring > 1.0f) return l.c.Fail(line, "Spring must be from 0 to 1");
        if (node.stiffness < 0.0f || node.stiffness > 1.0f) return l.c.Fail(line, "Stiffness must be from 0 to 1");
        if (node.gravity < -1.0f || node.gravity > 1.0f) return l.c.Fail(line, "Gravity must be from -1 to 1");
        if (node.massAmount <= 0.0f) return l.c.Fail(line, "Heaviness must be more than 0");
        if (node.massShape < 0.0f || node.massShape > float(cm::FalloffShape::Constant))
            return l.c.Fail(line, "unknown falloff shape");
        if (node.limitsYaw && node.minYaw > node.maxYaw) l.Warn(line, "Minimum yaw is above Maximum yaw");
        if (node.limitsPitch && node.minPitch > node.maxPitch) l.Warn(line, "Minimum pitch is above Maximum pitch");

        cm::SoftChain chain;
        chain.roots = roots;
        chain.optimizer = OptimizerOf(l.d, node.uid);
        chain.rootMoves = node.rootMoves;
        chain.align = node.align;
        chain.pull = node.pull;
        chain.spring = node.spring;
        chain.stiffness = node.stiffness;
        chain.gravity = node.gravity;
        chain.limitsAngle = node.limitsAngle;
        chain.angleLimit = Radians(node.angleLimit);
        chain.limitsYaw = node.limitsYaw;
        chain.minYaw = Radians(node.minYaw);
        chain.maxYaw = Radians(node.maxYaw);
        chain.limitsPitch = node.limitsPitch;
        chain.minPitch = Radians(node.minPitch);
        chain.maxPitch = Radians(node.maxPitch);
        for (const md::FalloffPoint& point : node.limitCurve)
            chain.limitCurve.push_back({point.place, point.value, point.corner});
        chain.massCenter = node.massCenter;
        chain.massRootWidth = node.massRootWidth;
        chain.massTipWidth = node.massTipWidth;
        chain.massAmount = node.massAmount;
        chain.massShape = cm::FalloffShape(int(node.massShape));
        l.c.in.softChains.push_back(std::move(chain));
    }
    return true;
}

// Each enabled node takes the enabled jigglebones under it; the compile reduces their chains (jigglechains.h).
bool JiggleChainOptimizers(Load& l) {
    for (const md::JiggleChainOptimize& node : l.d.jiggleChainOptimizers) {
        if (!node.enabled) continue;

        const std::string label = "Jigglebone Chain Optimize";
        const int line = l.Node(label);
        if (node.outputBones < 1) return l.c.Fail(line, "Output Bones must be 1 or more");

        cm::JiggleChainScope scope;
        scope.label = label;
        scope.outputBones = node.outputBones;
        scope.mergeBranches = node.mergeBranches;
        for (const md::Uid member : node.members) {
            const auto markup = std::ranges::find(l.d.boneMarkups, member, &md::BoneMarkupNode::uid);
            if (markup != l.d.boneMarkups.end() && markup->targetsBone() && markup->kind() == md::BoneMarkupKind::Jiggle)
                scope.bones.push_back(markup->bone);
        }
        l.c.in.jiggleChainScopes.push_back(std::move(scope));
    }
    return true;
}

// ---------------------------------------------------------------------------
// Level of detail
// ---------------------------------------------------------------------------

// A render mesh by its own name (matched without case, as the document does), else a source file name or a fused
// choice by its name.
source::Source* ModelNamed(ScriptState& c, const std::string& name) {
    for (const auto& [alias, source] : c.rendermeshes)
        if (_stricmp(alias.c_str(), name.c_str()) == 0)
            return source;
    return FindModelSource(c, name);
}

// Why the node's simplify settings would not compile, or empty. Studio's Validation shows the same sentences.
std::string SimplifyProblem(const source::SimplifySettings& s) {
    if (!(s.targetTriangles > 0.0f && s.targetTriangles <= 1.0f))
        return "Target Triangle Percent must be above 0 and at most 1";
    if (s.maxError < 0.0f) return "Maximum Error Percent cannot be negative";
    if (s.normalWeight < 0.0f || s.uvWeight < 0.0f || s.jointWeight < 0.0f)
        return "attribute simplification weights cannot be negative";
    if (s.weldVertices && s.weldTolerance <= 0.0f) return "Weld Position Tolerance must be above 0";
    return {};
}

bool Lods(Load& l) {
    ScriptState& c = l.c;
    const md::LodSettings& settings = l.d.lodSettings;
    if (settings.minLod) c.in.minLod = settings.minLod;
    if (settings.allowRootLods) c.in.allowRootLods = settings.allowRootLods;

    // The shadow LOD goes last wherever it sits in the list.
    std::vector<const md::LodNode*> order;
    for (const md::LodNode& node : l.d.lods)
        if (node.enabled && !node.shadow) order.push_back(&node);
    for (const md::LodNode& node : l.d.lods)
        if (node.enabled && node.shadow) { order.push_back(&node); break; }

    // Studio labels a LOD "LOD N" by this order, the root being LOD 0; the name is optional.
    for (std::size_t index = 0; index < order.size(); ++index) {
        const md::LodNode* node = order[index];
        std::string label = node->shadow ? "Shadow LOD" : "LOD " + std::to_string(index + 1);
        if (!node->name.empty()) label += " " + Quoted(node->name);
        const int line = l.Node(label);
        cm::ScriptLod lod;
        lod.switchValue = node->shadow ? -1.0f : node->switchValue;
        lod.facialAnimation = !node->shadow && node->facial;
        lod.useShadowLodMaterials = node->shadow && node->shadowMaterials;
        if (!node->shadow && lod.switchValue < 0.0f)
            return c.Fail(line, "$lod: negative switch values are reserved for $shadowlod");

        if (const std::string problem = SimplifyProblem(node->simplify); !problem.empty())
            return c.Fail(line, problem);
        lod.simplify = node->simplify;

        // Empty entries are skipped; materials are checked once every source has registered its materials.
        for (const md::LodComponent& component : node->removeComponents) {
            if (component.name.empty())
                continue;
            if (component.kind == md::LodComponentKind::Material) {
                lod.removedMaterials.push_back(component.name);
                continue;
            }
            const source::Source* source = ModelNamed(c, component.name);
            if (!source)
                return c.Fail(line, "removes mesh " + Quoted(component.name) + ", which is not a mesh of this model");
            lod.removedSources.push_back(source);
        }

        if (!ApplyLod(c, line, std::move(lod)))
            return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Physics and prefabs
// ---------------------------------------------------------------------------

pm::Vector3 Rotated(const pm::Vector3& euler, const pm::Vector3& v) {
    // Euler angles in degrees as one quaternion (x, then y, then z), the way a capsule is spun.
    const float hx = euler.x * pm::kDeg2Rad * 0.5f, hy = euler.y * pm::kDeg2Rad * 0.5f,
                hz = euler.z * pm::kDeg2Rad * 0.5f;
    const float cx = std::cos(hx), sx = std::sin(hx), cy = std::cos(hy), sy = std::sin(hy),
                cz = std::cos(hz), sz = std::sin(hz);
    const float w = cx * cy * cz + sx * sy * sz, x = sx * cy * cz - cx * sy * sz,
                y = cx * sy * cz + sx * cy * sz, z = cx * cy * sz - sx * sy * cz;
    const pm::Vector3 u{x, y, z};
    const pm::Vector3 t{2 * (u.y * v.z - u.z * v.y), 2 * (u.z * v.x - u.x * v.z), 2 * (u.x * v.y - u.y * v.x)};
    return {v.x + w * t.x + (u.y * t.z - u.z * t.y), v.y + w * t.y + (u.z * t.x - u.x * t.z),
            v.z + w * t.z + (u.x * t.y - u.y * t.x)};
}

const char* ImportTypeWord(cm::PhysicsImportType type) {
    return type == cm::PhysicsImportType::ToOneBone ? "singlejoint"
         : type == cm::PhysicsImportType::OneBoneOnly ? "singlehull" : "perjoint";
}

// A render mesh by its own name, as the script spells it.
std::string MeshAlias(ScriptState& c, const std::string& name) {
    for (const auto& entry : c.rendermeshes)
        if (_stricmp(entry.first.c_str(), name.c_str()) == 0)
            return entry.first;
    return name;
}

bool PhysicsShapeOf(Load& l, int line, const md::PhysicsShape& shape) {
    ScriptState& c = l.c;
    using Type = md::PhysicsShapeType;
    cm::PhysicsShape sh;
    sh.parentBone = shape.bone;

    if (shape.type == Type::Box || shape.type == Type::Sphere || shape.type == Type::Capsule) {
        sh.kind = cm::PhysicsShapeKind::Primitive;
        sh.name = shape.bone;
        const std::string where = "$physicsshape primitive";
        if (shape.type == Type::Box) {
            if (shape.min.x == shape.max.x || shape.min.y == shape.max.y || shape.min.z == shape.max.z)
                return c.Fail(line, where + " box: box is flat");
            source::TessellateBox(shape.min, shape.max, shape.angles, sh.primitivePoints);
        } else if (shape.type == Type::Sphere) {
            if (!(shape.radius > 0.0f))
                return c.Fail(line, where + " sphere: radius must be greater than 0");
            source::TessellateSphere(shape.center, shape.radius, shape.segments, sh.primitivePoints);
        } else {
            if (!(shape.radius > 0.0f) && !(shape.endRadius > 0.0f))
                return c.Fail(line, where + " capsule: needs a radius greater than 0");
            // The segment is spun about its midpoint.
            const pm::Vector3 center{(shape.min.x + shape.max.x) * 0.5f, (shape.min.y + shape.max.y) * 0.5f,
                                     (shape.min.z + shape.max.z) * 0.5f};
            const auto end = [&](const pm::Vector3& p) {
                const pm::Vector3 r = Rotated(shape.angles, {p.x - center.x, p.y - center.y, p.z - center.z});
                return pm::Vector3{center.x + r.x, center.y + r.y, center.z + r.z};
            };
            source::TessellateCapsule(end(shape.min), end(shape.max), shape.radius, shape.endRadius,
                                      shape.segments, sh.primitivePoints);
        }
        for (pm::Vector3& p : sh.primitivePoints)
            p = {p.x * c.in.scale, p.y * c.in.scale, p.z * c.in.scale};
        return ApplyPhysShapeAdd(c, line, std::move(sh));
    }

    sh.offsetOrigin = {shape.offsetOrigin.x * c.in.scale, shape.offsetOrigin.y * c.in.scale,
                       shape.offsetOrigin.z * c.in.scale};
    sh.offsetAngles = shape.offsetAngles;
    sh.offsetAnglesSet = shape.offsetAngles.x != 0 || shape.offsetAngles.y != 0 || shape.offsetAngles.z != 0;
    sh.importScale = shape.importScale;
    sh.maxConvex = shape.maxConvex;

    std::string mode, ref;
    if (shape.type == Type::FromFile) {
        const md::SourceFile* file = l.d.findSource(shape.source);
        if (!file) return c.Fail(line, "$physicsshape fromfile: the shape has no source");
        mode = "fromfile";
        ref = VirtualName(shape.source, *file);
        sh.kind = cm::PhysicsShapeKind::FromFile;
        sh.importType = shape.importType;
        sh.concave = shape.concave;
        sh.remove2d = shape.remove2d;
    } else {
        mode = shape.type == Type::FromRenderMesh ? "fromrendermesh" : "fromrender";
        ref = shape.type == Type::FromRenderMesh ? MeshAlias(c, shape.renderMesh) : std::string();
        sh.kind = cm::PhysicsShapeKind::FromRender;
        sh.decimationFactor = shape.decimationFactor;
        sh.concavity = shape.concavity;
        sh.maxHulls = shape.maxHulls;
        sh.maxDepth = shape.maxDepth;
        sh.cullWeight = shape.cullWeight;
        sh.extraSkinnedBones = shape.extraBones;
        if (shape.type == Type::FromRender)
            for (const std::string& name : shape.excludedMeshes) sh.exceptionMeshNames.push_back(MeshAlias(c, name));
        if (shape.maxHulls < 0 || shape.maxHulls > limits::kMaxConvexPieces)
            return c.Fail(line, "$physicsshape " + mode + ": maxhulls must be between 0 and " +
                                    std::to_string(limits::kMaxConvexPieces));
        if (shape.maxDepth < 0 || shape.maxDepth > 10)
            return c.Fail(line, "$physicsshape " + mode + ": maxdepth must be between 0 and 10");
    }
    if (!ApplyPhysShape(c, line, mode, ref, ImportTypeWord(sh.importType), sh))
        return false;
    return ApplyPhysShapeAdd(c, line, std::move(sh));
}

bool Physics(Load& l) {
    ScriptState& c = l.c;
    const md::PhysicsSettings& s = l.d.physics;
    const bool any = std::ranges::any_of(l.d.physicsNodes, [](const md::PhysicsNode& node) { return node.enabled; });
    if (!any) return true;

    c.in.physMass = s.mass;
    c.in.physAutoMass = s.autoMass;
    c.in.physMassCenter = s.massCenter;
    c.in.physMassCenterSet = s.massCenterSet;
    c.in.physRootBone = s.rootBone;
    c.in.physNoSelfCollisions = s.noSelfCollisions;
    c.in.physAssumeWorldspace = s.assumeWorldSpace;
    c.in.physDamping = s.damping;
    c.in.physRotdamping = s.rotationDamping;
    c.in.physInertia = s.inertia;
    c.in.physDrag = s.drag;
    c.in.physWeldPosition = s.weldPosition;
    c.in.physWeldNormal = s.weldNormal;
    c.in.physName = s.fileName;
    if (s.animatedFriction) {
        c.in.physHasAnimatedFriction = true;
        c.in.physAnimFrictionMin = s.frictionMin;
        c.in.physAnimFrictionMax = s.frictionMax;
        c.in.physAnimFrictionTimeIn = s.frictionIn;
        c.in.physAnimFrictionTimeOut = s.frictionOut;
        c.in.physAnimFrictionTimeHold = s.frictionHold;
    }

    const size_t shapesBefore = c.in.physShapes.size();
    int firstLine = 0;
    for (const md::PhysicsNode& node : l.d.physicsNodes) {
        if (!node.enabled) continue;

        const int line = l.Node((node.isShape() ? "Physics Shape: " : "Physics: ") + Quoted(node.name));
        if (!firstLine) firstLine = line;

        if (const auto* shape = std::get_if<md::PhysicsShape>(&node.value)) {
            if (!PhysicsShapeOf(l, line, *shape))
                return false;
        } else if (const auto* joint = std::get_if<md::PhysicsJoint>(&node.value)) {
            if (joint->bone.empty()) continue;

            cm::PhysicsJoint* target = nullptr;
            for (auto& entry : c.in.physJoints)
                if (_stricmp(entry.bonename.c_str(), joint->bone.c_str()) == 0) { target = &entry; break; }
            if (!target) {
                c.in.physJoints.emplace_back();
                target = &c.in.physJoints.back();
                target->bonename = joint->bone;
            }
            for (int axis = 0; axis < 3; ++axis) {
                const md::PhysicsAxis& a = joint->axes[static_cast<size_t>(axis)];
                if (a.mode == md::PhysicsAxisMode::Unset) continue;
                for (const cm::PhysicsJointAxis& e : target->axes)
                    if (e.axis == axis)
                        return c.Fail(line, "$physicsjoint \"" + joint->bone + "\": axis " +
                                                std::string(1, "xyz"[axis]) + " is written more than once");

                cm::PhysicsJointAxis out;
                out.axis = axis;
                out.type = a.mode == md::PhysicsAxisMode::Free ? 0 : a.mode == md::PhysicsAxisMode::Limit ? 1 : 2;
                if (out.type == 1) {
                    out.min = a.min;
                    out.max = a.max;
                }
                out.friction = a.friction;
                target->axes.push_back(out);
            }
        } else if (const auto* body = std::get_if<md::PhysicsBody>(&node.value)) {
            if (body->bone.empty()) continue;

            for (const cm::PhysicsMarkup& e : c.in.physMarkups)
                if (_stricmp(e.bonename.c_str(), body->bone.c_str()) == 0)
                    return c.Fail(line, "$physicsmarkup \"" + body->bone + "\": two nodes name this body");

            cm::PhysicsMarkup mk;
            mk.name = mk.bonename = body->bone;
            if (body->mode == md::PhysicsBodyMode::Skip) mk.skip = true;
            if (body->mode == md::PhysicsBodyMode::Merge) mk.mergeInto = body->mergeInto;
            if (body->massMode == md::PhysicsMassMode::Fixed) {
                if (body->mass <= 0.0f)
                    return c.Fail(line, "$physicsmarkup \"" + body->bone + "\": mass must be greater than 0");
                mk.mass = body->mass;
                mk.massSet = true;
            } else if (body->massMode == md::PhysicsMassMode::Bias) {
                mk.massBias = body->massBias;
                mk.massBiasSet = true;
            }
            if (body->inertiaSet) { mk.inertia = body->inertia; mk.inertiaSet = true; }
            if (body->dampingSet) { mk.damping = body->damping; mk.dampingSet = true; }
            if (body->rotationDampingSet) { mk.rotdamping = body->rotationDamping; mk.rotdampingSet = true; }
            c.in.physMarkups.push_back(std::move(mk));
        } else if (const auto* pair = std::get_if<md::PhysicsPair>(&node.value)) {
            if (pair->first.empty() || pair->second.empty()) continue;

            if (pair->collide) {
                cm::PhysicsCollidePair entry;
                entry.a = pair->first;
                entry.b = pair->second;
                c.in.physCollidePairs.push_back(std::move(entry));
                continue;
            }
            auto& pairs = c.in.physCollidePairs;
            const size_t before = pairs.size();
            std::erase_if(pairs, [&](const cm::PhysicsCollidePair& p) {
                return (_stricmp(p.a.c_str(), pair->first.c_str()) == 0 && _stricmp(p.b.c_str(), pair->second.c_str()) == 0) ||
                       (_stricmp(p.a.c_str(), pair->second.c_str()) == 0 && _stricmp(p.b.c_str(), pair->first.c_str()) == 0);
            });
            if (pairs.size() == before)
                l.Warn(line, "no collide pair of \"" + pair->first + "\" and \"" + pair->second + "\" above it to remove");
        }
    }
    if (c.in.physShapes.size() == shapesBefore)
        c.shapelessPhysicsModelLine = firstLine;
    return true;
}

// After every authored node: an authored name beats a prefab's, and any authored hitbox set blocks
// the imported ones.
bool Prefabs(Load& l) {
    ScriptState& c = l.c;
    for (const md::PrefabNode& node : l.d.prefabs) {
        if (!node.imports()) continue;

        const md::SourceFile* file = l.d.findSource(node.source);
        if (!file) continue;

        const int line = l.Node("Prefab: " + Quoted(node.name));
        if (node.kind == md::PrefabKind::Joints) {
            if (!node.jigglebones && !node.proceduralbones && !node.hitboxes && !node.attachments)
                continue;
            HitboxImport hitboxes;
            for (const md::HitboxSetRename& rename : node.hitboxSetRenames)
                if (rename.enabled && rename.complete()) hitboxes.renames.emplace_back(rename.from, rename.to);
            if (!ApplyDataModelJoints(c, line, VirtualName(node.source, *file), node.jigglebones, node.proceduralbones,
                                      node.hitboxes, node.attachments, &hitboxes))
                return false;
        } else if (!ApplyDataModelPhysics(c, line, VirtualName(node.source, *file))) {
            return false;
        }
    }
    return true;
}
// ---------------------------------------------------------------------------
// Flex graph, wrinkle scales and morph splits
// ---------------------------------------------------------------------------

// A wrinkle that names no morph of the model is ignored with a warning, a split silently, so one
// .mdlasm can serve characters with different morphs; the graph registers once the morph descs exist.
bool Flex(Load& l) {
    ScriptState& c = l.c;
    const md::Document& d = l.d;
    if (d.flexNodes.empty() && d.flexWrinkles.empty() && d.flexSplits.empty() && d.flexLocalVars.empty())
        return true;

    std::map<std::string, std::string> morphs;
    for (const auto& entry : c.rendermeshes)
        for (const source::SrcFlexKey& key : entry.second->flexkeys) {
            std::string lower = key.name;
            std::ranges::transform(lower, lower.begin(), [](unsigned char ch) { return char(std::tolower(ch)); });
            morphs.emplace(std::move(lower), key.name);
        }
    const auto spelled = [&](const std::string& name) -> const std::string* {
        std::string lower = name;
        std::ranges::transform(lower, lower.begin(), [](unsigned char ch) { return char(std::tolower(ch)); });
        const auto found = morphs.find(lower);
        return found == morphs.end() ? nullptr : &found->second;
    };

    for (const md::FlexWrinkle& wrinkle : d.flexWrinkles) {
        if (wrinkle.source)
            continue;
        const std::string* morph = spelled(wrinkle.morph);
        if (!morph && wrinkle.imported)
            continue;
        if (!morph) {
            l.Warn(l.Node("Wrinkle Scale: " + Quoted(wrinkle.morph)), "names no morph of the model and is ignored");
            continue;
        }
        source::WrinkleScaleOption option;
        option.line = l.Node("Wrinkle Scale: " + Quoted(wrinkle.morph));
        option.shape = *morph;
        option.scale = wrinkle.scale;
        c.wrinkleScales.push_back(std::move(option));
    }
    for (const md::FlexSplit& split : d.flexSplits) {
        if (!split.split)
            continue;
        const std::string* morph = spelled(split.morph);
        if (!morph)
            continue;
        const bool listed = std::ranges::any_of(c.manual.stereoSplits, [&](const auto& entry) {
            return _stricmp(entry.name.c_str(), morph->c_str()) == 0;
        });
        if (!listed) {
            const float factor = split.source ? 0.0f : split.factor;
            c.manual.stereoSplits.push_back({*morph, factor, !split.source});
        }
    }

    const md::Document* document = &d;
    c.manual.custom = [document](cm::CompileInput& in, std::string* err) {
        return md::RegisterFlexGraph(*document, in, err);
    };
    return true;
}


// ---------------------------------------------------------------------------
// Animation Graph
// ---------------------------------------------------------------------------

// The name a diagnostic gives a graph node.
std::string AnimNodeLabel(const md::Document& d, md::Uid uid) {
    const md::AnimNode* node = d.findAnimNode(uid);
    if (!node || node->name.empty())
        return "Animation Graph";
    return "Animation Graph " + Quoted(node->name);
}

bool Animations(Load& l) {
    ScriptState& c = l.c;
    const bool framesOnly = std::all_of(l.d.animNodes.begin(), l.d.animNodes.end(), [](const md::AnimNode& node) {
        return node.type == md::AnimNodeType::Frame;
    });
    if (framesOnly && l.d.poseParameters.empty())
        return true;

    const md::AnimScript script = md::emitAnimScript(l.d);
    if (!script.problems.empty()) {
        const md::Problem& first = script.problems.front();
        return c.Fail(l.Node(AnimNodeLabel(l.d, first.node)), first.message);
    }
    md::WarnAnimationInputs(l.d, script);

    for (const cm::WeightList& list : script.weightLists)
        if (!ApplyWeightList(c, l.Node("Weight List " + Quoted(list.name)), list))
            return false;
    for (const cm::PoseParam& param : script.poseParams)
        if (!ApplyPoseParameter(c, l.Node("Pose Parameter " + Quoted(param.name)), param))
            return false;
    c.in.xnodes = script.xnodes;

    // Animations first, so a sequence can name them; `at` maps an emitted animation to its place in the list.
    std::vector<int> at(script.anims.size(), -1);
    for (size_t i = 0; i < script.anims.size(); ++i) {
        cm::CompileInput::InAnim anim = script.anims[i].anim;
        const int node = l.Node(AnimNodeLabel(l.d, script.anims[i].node));
        using Command = cm::CompileInput::InAnim::InCmd;
        const auto skipsNothing = [](const Command& cmd) { return cmd.kind == Command::Compress && cmd.compressFrames < 1; };
        if (std::ranges::any_of(anim.cmds, skipsNothing))
            return c.Fail(node, "the frame skip of a Compress must be 1 or more");

        if (script.anims[i].source) {
            const md::SourceFile* source = l.d.findSource(script.anims[i].source);
            if (!source)
                return c.Fail(node, "the animation source is missing");
            anim.source = LoadAnimationSource(c, node, VirtualName(script.anims[i].source, *source));
            if (!anim.source)
                return false;
        }

        if (!anim.name.empty() && anim.name[0] == '@') {
            at[i] = AddImpliedAnimation(c, std::move(anim));
        } else {
            const std::string name = anim.name;
            if (!ApplyAnimation(c, node, std::move(anim)))
                return false;
            at[i] = c.namedAnims[name];
        }
    }

    for (const md::AnimScriptInclude& include : script.includeModels)
        if (!ApplyIncludeModel(c, l.Node(AnimNodeLabel(l.d, include.node)), "Include Model", include.path))
            return false;

    for (const md::AnimScriptSequence& entry : script.sequences) {
        cm::CompileInput::InSequence seq = entry.sequence;
        if (seq.isDeclare) {
            if (seq.name.empty())
                return c.Fail(l.Node(AnimNodeLabel(l.d, entry.node)), "the declared sequence has no name");
            ApplyDeclareSequence(c, std::move(seq.name));
            continue;
        }

        std::vector<int> blends;
        if (seq.blendAnims.empty())
            blends.push_back(at[static_cast<size_t>(seq.animIndex)]);
        for (const int index : seq.blendAnims)
            blends.push_back(at[static_cast<size_t>(index)]);
        seq.blendAnims.clear();

        if (!ApplySequence(c, l.Node(AnimNodeLabel(l.d, entry.node)), std::move(seq), std::move(blends), /*inherit=*/false))
            return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Game Data
// ---------------------------------------------------------------------------

// The compile makes each from the finished model. WarnInputs reports a repeated name, whose first node wins.
bool FirstPersonLegs(Load& l) {
    ScriptState& c = l.c;
    for (const md::FirstPersonLegsNode& node : l.d.firstPersonLegs) {
        if (!node.enabled) continue;

        const int line = l.Node(node.model.empty() ? "First Person Legs" : "First Person Legs: " + Quoted(node.model));
        const std::string name = StripExtension(node.model);
        if (name.empty()) return c.Fail(line, "the model has no name");
        if (cm::SameModelName(name, c.in.outname)) return c.Fail(line, "the model has the same name as the main model");
        if (node.ownScale && node.scale == 0.0f) return c.Fail(line, "its own scale is 0");

        const bool repeated = std::ranges::any_of(c.in.firstPersonLegs, [&](const cm::FirstPersonLegs& other) {
            return cm::SameModelName(other.outname, name);
        });
        if (repeated) continue;

        cm::FirstPersonLegs& legs = c.in.firstPersonLegs.emplace_back();
        legs.outname = name;
        legs.chest = node.chest;
        legs.spine = node.spine;
        legs.crouchPoses = node.crouchPoses;
        legs.shoulders = node.shoulders;
        legs.culls = node.culls;
        legs.label = c.nodeLabels[static_cast<size_t>(line)];
        if (node.ownScale) legs.ownScale = cm::OwnScale{node.scaleMode == md::LegsScaleMode::Overwrite, node.scale};
    }
    return true;
}

// The passes, in the order the commands need.
constexpr Pass kPasses[] = {
    Definition,
    MaterialDirectories,
    BoneDefinitions,
    BoneFlags,
    BoneContents,
    Meshes,
    CloneMorphs,
    SourceSkeletonEdits,
    Groups,
    Lods,
    MaterialReplaces,
    TextureGroups,
    Face,
    SetFlexes,
    SetBindPoses,
    Attachments,
    Hitboxes,
    BoneMarkups,
    SoftChains,
    JiggleChainOptimizers,
    Animations,
    Physics,
    Prefabs,
    Flex,
    RenderDefinition,
    FirstPersonLegs,
};

} // namespace

namespace {

// The boxes are stored in the size the model has at its own scale, so they change by the ratio of the two. Everything else
// that follows a scale reads it from the definition.
void ApplyOwnScale(md::Document& document, const cm::OwnScale& own) {
    const float before = document.definition.scale;
    const float after = own.overwrite ? own.value : before * own.value;
    document.definition.scale = after;
    if (before == 0.0f) return;

    const float ratio = after / before;
    const auto scaled = [ratio](const pm::Vector3& v) { return pm::Vector3{v.x * ratio, v.y * ratio, v.z * ratio}; };
    for (md::DefinitionNodeEntry& node : document.definitionNodes) {
        if (node.kind != md::DefinitionNode::BoundingBox && node.kind != md::DefinitionNode::ViewBox) continue;

        node.box[0] = scaled(node.box[0]);
        node.box[1] = scaled(node.box[1]);
        if (ratio < 0.0f) std::swap(node.box[0], node.box[1]);
    }
}

// A scale below 0 mirrors the model and swaps the corners of its hitboxes.
void OrderHitboxCorners(cm::CompileInput& in) {
    const auto order = [](float& low, float& high) {
        if (low > high) std::swap(low, high);
    };
    for (cm::HitboxSet& set : in.hitboxsets) {
        for (cm::HitBox& box : set.hitboxes) {
            order(box.bmin.x, box.bmax.x);
            order(box.bmin.y, box.bmax.y);
            order(box.bmin.z, box.bmax.z);
        }
    }
}

} // namespace

bool IsMdlAsmPath(const char* path) {
    const auto file = pulse::FilePath(path);
    return _stricmp(file.extension().string().c_str(), ".mdlasm") == 0 || md::IsPrefabPath(file);
}

bool LoadMdlAsm(const char* rawPath, compile::CompileInput& out, std::string* err,
                const std::optional<compile::OwnScale>& scale) {
    const std::filesystem::path path = std::filesystem::absolute(pulse::FilePath(rawPath)).lexically_normal();

    if (md::IsPrefabPath(path)) {
        if (err) *err = path.filename().string() + ": a prefab is not compiled on its own; compile an assembly that imports it.";
        return false;
    }

    md::Document document;
    try {
        document = md::LoadDocument(path.string());
    } catch (const std::exception& error) {
        if (err) *err = path.filename().string() + ": " + error.what();
        return false;
    }

    // Prefab files are read from disk beside the assembly; a missing or broken one fails the compile.
    const md::PrefabResult prefabs = md::MergePrefabs(document, path);
    for (const auto& file : prefabs.files)
        if (std::filesystem::is_regular_file(file)) pulse::dependencies::Note(file.string(), pulse::dependencies::Kind::Script);
    if (!prefabs.problems.empty()) {
        if (err) *err = path.filename().string() + ": " + prefabs.problems.front();
        return false;
    }
    for (const std::string& tag : document.unknownChunks)
        pulse::diag::WarnAt({}, "the model assembly has a section \"" + tag + "\" this compiler does not know; it was ignored");
    for (const std::string& text : prefabs.warnings) pulse::diag::WarnAt({}, text);
    md::WarnInputs(document);
    if (scale) ApplyOwnScale(document, *scale);

    pulse::dependencies::Note(path.string(), pulse::dependencies::Kind::Script);

    ScriptState c{out};
    c.err = err;
    c.file = path.filename().string();
    c.curDir = path.parent_path();
    c.sourceDirStack.push_back(c.curDir);
    c.nodeLabels.push_back(std::string());
    for (const md::SourceFile& source : document.sources)
        if (source.bytes) c.memorySources[VirtualName(source.uid, source)] = source.bytes;
    for (const auto& [uid, source] : document.inheritedSources)
        if (source->bytes) c.memorySources[VirtualName(uid, *source)] = source->bytes;
    out.mdlPath = rawPath;

    Load load{c, document};
    for (const Pass pass : kPasses) {
        const bool ok = pass(load);
        pulse::diag::Current() = {};
        if (!ok)
            return false;
    }
    if (!FinishScript(c, out, err)) return false;

    if (scale) OrderHitboxCorners(out);
    return true;
}

} // namespace pulse::loader
