// mdlasmprefab.cpp - Assembly prefab merge; the rules are in mdlasmprefab.h.

#include "mdlasm/mdlasmprefab.h"
#include "mdlasm/mdlasmanim.h"
#include "pulselimits.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <functional>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <string_view>
#include <system_error>
#include <type_traits>

namespace pulse::mdlasm {
namespace {

bool SameName(std::string_view a, std::string_view b)
{
    return std::ranges::equal(a, b, [](unsigned char x, unsigned char y) { return std::tolower(x) == std::tolower(y); });
}

std::string Quoted(std::string_view text)
{
    return "\"" + std::string(text) + "\"";
}

std::string Utf8(const std::filesystem::path& path)
{
    const auto text = path.generic_u8string();
    return {text.begin(), text.end()};
}

// Imports one prefab file's nodes into the merged document for one local prefab node.
// A nested definition whose owner a local one beat sits in that local definition of the same bone.
void AdoptNestedDefinitions(Document& merged, const Document& source, Uid prefab, std::size_t first)
{
    const auto within = [&](Uid uid, Uid ancestor) {
        for (auto depth = merged.bones.size() + 1; uid && depth; --depth) {
            if (uid == ancestor) return true;

            const auto* bone = merged.findBoneDefinition(uid);
            uid = bone ? bone->owner : 0;
        }
        return false;
    };

    for (auto i = first; i < merged.bones.size(); ++i) {
        const Uid owner = merged.bones[i].owner;
        if (!owner || merged.findBoneDefinition(owner)) continue;

        const auto beaten = std::ranges::find_if(source.bones, [&](const BoneDefinition& bone) {
            return ImportedNodeUid(prefab, bone.uid) == owner;
        });
        merged.bones[i].owner = 0;
        if (beaten == source.bones.end()) continue;

        const auto local = std::ranges::find_if(merged.bones, [&](const BoneDefinition& bone) {
            return bone.enabled && SameName(bone.bone, beaten->bone);
        });
        if (local != merged.bones.end() && !within(local->uid, merged.bones[i].uid))
            merged.bones[i].owner = local->uid;
    }
}

// The conflict name of a Model Definition node: one node of each kind applies.
std::string_view DefinitionNodeKey(DefinitionNode kind)
{
    switch (kind) {
    case DefinitionNode::Render: return "render";
    case DefinitionNode::BoundingBox: return "bbox";
    case DefinitionNode::ViewBox: return "cbox";
    case DefinitionNode::LightingOrigin: return "illum";
    }
    return {};
}

class Importer
{
public:
    Importer(Document& merged, const Document& source, Uid prefab) : merged_(merged), source_(source), prefab_(prefab) {}

    Uid Mapped(Uid uid) const { return uid ? ImportedNodeUid(prefab_, uid) : 0; }
    // The file's own uids of the rows taken in.
    const std::set<Uid>& Taken() const { return taken_; }

    // An enabled folder of the same name in the same band of the merged document keeps the prefab folder and all it
    // holds out.
    void Folders(PrefabScope scope)
    {
        const auto activeFolderNamed = [&](const auto& self, const std::vector<OutlineItem>& items,
                                           const std::string& name) -> bool {
            return std::ranges::any_of(items, [&](const OutlineItem& other) {
                const auto* local = other.row.type == RowType::Folder ? merged_.findFolder(other.row.uid) : nullptr;
                if (local && merged_.folderActive(local->uid) && SameName(local->name, name)) return true;
                return self(self, other.children, name);
            });
        };
        std::vector<const OutlineItem*> beaten;
        VisitOutline(source_, [&](const OutlineItem& item, Band band, const OutlineItem*) {
            if (item.row.type != RowType::Folder || !InScope(scope, band)) return;

            const auto* folder = source_.findFolder(item.row.uid);
            if (folder && activeFolderNamed(activeFolderNamed, merged_.outline[std::size_t(band)], folder->name))
                beaten.push_back(&item);
        });

        const auto drop = [&](const auto& self, const OutlineItem& item) -> void {
            if (!dropped_.insert(item.row.uid).second) return;
            for (const auto& child : item.children) self(self, child);
        };
        for (const auto* item : beaten) drop(drop, *item);

        VisitOutline(source_, [&](const OutlineItem& item, Band band, const OutlineItem*) {
            if (item.row.type != RowType::Folder || !InScope(scope, band) || dropped_.contains(item.row.uid)) return;

            const auto* folder = source_.findFolder(item.row.uid);
            if (!folder) return;

            auto copy = *folder;
            copy.uid = Mapped(folder->uid);
            if (const auto* local = merged_.findImportedSwitch(prefab_, folder->uid)) copy.enabled = local->enabled;
            merged_.folders.push_back(std::move(copy));
            taken_.insert(folder->uid);
        });
    }

    static bool InScope(PrefabScope scope, Band band)
    {
        return scope == PrefabScope::All || ScopeBand(scope) == band;
    }

    // `key` is the conflict name, empty for a node that never conflicts; `beaten` adds conflicts of its own.
    template<class Node, class Key, class Adjust>
    void Nodes(std::vector<Node>& target, const std::vector<Node>& from, Key key, Adjust adjust,
               const std::type_identity_t<std::function<bool(const Node&)>>& beaten = {})
    {
        for (const auto& node : from) {
            if (dropped_.contains(node.uid)) continue;

            const std::string name = key(node);
            const bool taken = !name.empty() && std::ranges::any_of(target, [&](const Node& other) {
                return other.enabled && SameName(key(other), name);
            });
            if (taken || (beaten && beaten(node))) continue;

            auto copy = node;
            copy.uid = Mapped(node.uid);
            adjust(copy);
            ApplySwitch(copy, node.uid);
            target.push_back(std::move(copy));
            taken_.insert(node.uid);
        }
    }

    template<class Node, class Key>
    void Nodes(std::vector<Node>& target, const std::vector<Node>& from, Key key)
    {
        Nodes(target, from, key, [](Node&) {});
    }

    // A prefab mesh a group names: its import, else the local mesh of its name, else its id with nothing behind it.
    Uid MeshFor(Uid original) const
    {
        const auto source = std::ranges::find(source_.meshes, original, &MeshEntry::uid);
        const Uid imported = Mapped(original);
        if (std::ranges::find(merged_.meshes, imported, &MeshEntry::uid) != merged_.meshes.end() || source == source_.meshes.end())
            return imported;

        const auto local = std::ranges::find_if(merged_.meshes, [&](const MeshEntry& other) {
            return other.enabled && SameName(other.edit.name, source->edit.name);
        });
        return local == merged_.meshes.end() ? imported : local->uid;
    }

private:
    // The importing file's own switch replaces the prefab's state of the node; the folders around it decide the rest
    // once its row is in the merged tree.
    template<class Node>
    void ApplySwitch(Node& node, Uid original) const
    {
        if (const auto* local = merged_.findImportedSwitch(prefab_, original)) {
            if constexpr (requires { node.userEnabled; }) node.userEnabled = local->enabled;
            node.enabled = local->enabled;
        }
    }

    Document& merged_;
    const Document& source_;
    Uid prefab_;
    std::set<Uid> dropped_, taken_;
};

struct InheritField
{
    InheritCategory category;
    std::string_view key;
    void (*copy)(Document& to, const Document& from);
};

template<auto Section, auto Member>
void CopyField(Document& to, const Document& from)
{
    (to.*Section).*Member = (from.*Section).*Member;
}

template<auto Member>
constexpr InheritField DefinitionField(InheritCategory category, std::string_view key)
{
    return {category, key, CopyField<&Document::definition, Member>};
}

template<auto Member>
constexpr InheritField PhysicsField(std::string_view key)
{
    return {InheritCategory::Physics, key, CopyField<&Document::physics, Member>};
}

// The Properties values each category inherits, by stored key; mirrors Studio's inherit.cpp.
constexpr InheritField kInheritFields[]{
    DefinitionField<&ModelDefinition::surfaceProp>(InheritCategory::ModelDefinition, "surfaceprop"),
    DefinitionField<&ModelDefinition::contents>(InheritCategory::ModelDefinition, "contents"),
    DefinitionField<&ModelDefinition::scale>(InheritCategory::ModelDefinition, "scale"),
    DefinitionField<&ModelDefinition::origin>(InheritCategory::ModelDefinition, "origin"),
    DefinitionField<&ModelDefinition::rotationMode>(InheritCategory::ModelDefinition, "rotation"),
    DefinitionField<&ModelDefinition::angles>(InheritCategory::ModelDefinition, "angles"),
    DefinitionField<&ModelDefinition::weightFitPoses>(InheritCategory::ModelDefinition, "weightfitposes"),
    DefinitionField<&ModelDefinition::boneCullMethod>(InheritCategory::Skeleton, "bonecull"),
    DefinitionField<&ModelDefinition::rootBone>(InheritCategory::Skeleton, "rootbone"),
    DefinitionField<&ModelDefinition::eyePosition>(InheritCategory::FaceMarkup, "eyeposition"),
    DefinitionField<&ModelDefinition::eyeAutoHeight>(InheritCategory::FaceMarkup, "eyeautoheight"),
    DefinitionField<&ModelDefinition::eyeMaxDeflection>(InheritCategory::FaceMarkup, "eyemaxdeflection"),
    DefinitionField<&ModelDefinition::forcePhonemeCrossfade>(InheritCategory::FaceMarkup, "forcephonemecrossfade"),
    InheritField{InheritCategory::Lods, "allowrootlods", CopyField<&Document::lodSettings, &LodSettings::allowRootLods>},
    PhysicsField<&PhysicsSettings::rootBone>("rootbone"),
    PhysicsField<&PhysicsSettings::autoMass>("automass"),
    PhysicsField<&PhysicsSettings::mass>("mass"),
    PhysicsField<&PhysicsSettings::massCenterSet>("masscenterset"),
    PhysicsField<&PhysicsSettings::massCenter>("masscenter"),
    PhysicsField<&PhysicsSettings::noSelfCollisions>("noselfcollisions"),
    PhysicsField<&PhysicsSettings::assumeWorldSpace>("assumeworldspace"),
    PhysicsField<&PhysicsSettings::damping>("damping"),
    PhysicsField<&PhysicsSettings::rotationDamping>("rotationdamping"),
    PhysicsField<&PhysicsSettings::inertia>("inertia"),
    PhysicsField<&PhysicsSettings::drag>("drag"),
    PhysicsField<&PhysicsSettings::weldPosition>("weldposition"),
    PhysicsField<&PhysicsSettings::weldNormal>("weldnormal"),
    PhysicsField<&PhysicsSettings::fileName>("filename"),
    PhysicsField<&PhysicsSettings::animatedFriction>("animatedfriction"),
    PhysicsField<&PhysicsSettings::frictionMin>("frictionmin"),
    PhysicsField<&PhysicsSettings::frictionMax>("frictionmax"),
    PhysicsField<&PhysicsSettings::frictionIn>("frictionin"),
    PhysicsField<&PhysicsSettings::frictionHold>("frictionhold"),
    PhysicsField<&PhysicsSettings::frictionOut>("frictionout"),
};

// The category that imports the nodes of a band; mirrors Studio's inherit.cpp.
std::optional<InheritCategory> InheritCategoryOf(PrefabScope scope)
{
    switch (scope) {
    case PrefabScope::Meshes: return InheritCategory::Meshes;
    case PrefabScope::ModelGroups: return InheritCategory::ModelGroups;
    case PrefabScope::MaterialMarkup: return InheritCategory::MaterialMarkup;
    case PrefabScope::Lods: return InheritCategory::Lods;
    case PrefabScope::Skeleton: return InheritCategory::Skeleton;
    case PrefabScope::ProceduralBones: return InheritCategory::ProceduralBones;
    case PrefabScope::Attachments: return InheritCategory::Attachments;
    case PrefabScope::Eyeballs: return InheritCategory::FaceMarkup;
    case PrefabScope::Hitboxes: return InheritCategory::Hitboxes;
    case PrefabScope::Physics: return InheritCategory::Physics;
    case PrefabScope::TextureGroups: return InheritCategory::TextureGroups;
    case PrefabScope::Jigglebones: return InheritCategory::Jigglebones;
    case PrefabScope::IkData: return InheritCategory::IkData;
    case PrefabScope::BoneMarkup: return InheritCategory::BoneMarkup;
    case PrefabScope::PhysicsShapes: return InheritCategory::PhysicsShapes;
    case PrefabScope::GameData: return InheritCategory::GameData;
    default: return std::nullopt;
    }
}

// Copies every field of `category` the document does not override from the prefab file.
void ApplyInheritance(Document& document, const Document& from, InheritCategory category)
{
    const auto& overrides = document.inherits[std::size_t(category)].overrides;
    for (const auto& field : kInheritFields)
        if (field.category == category && std::ranges::find(overrides, field.key) == overrides.end()) field.copy(document, from);
}

// The file's sources and those it inherits from its own prefabs, under the uids prefab node `prefab` maps them to.
void InheritSources(Document& merged, Uid prefab, std::shared_ptr<const Document> file)
{
    for (const auto& source : file->sources) merged.inheritedSources.try_emplace(ImportedNodeUid(prefab, source.uid), &source);
    for (const auto& [uid, source] : file->inheritedSources) merged.inheritedSources.try_emplace(ImportedNodeUid(prefab, uid), source);
    merged.prefabFiles.push_back(std::move(file));
}

// Returns the file's own uids of the rows it took in.
std::set<Uid> ImportOutliner(Document& merged, const Document& source, const PrefabNode& node)
{
    Importer importer(merged, source, node.uid);
    const auto scope = node.scope;
    const auto has = [&](PrefabScope category) { return scope == PrefabScope::All || scope == category; };
    const auto name = [](const auto& entry) { return entry.name; };
    const auto unnamed = [](const auto&) { return std::string(); };

    importer.Folders(scope);
    if (scope == PrefabScope::All) {
        // One node of each kind applies, so a kind an enabled node of the merged document already has keeps it out.
        importer.Nodes(merged.definitionNodes, source.definitionNodes, [](const DefinitionNodeEntry& entry) {
            return std::string(DefinitionNodeKey(entry.kind));
        });
    }

    // The edits of every category share one list, and a name only conflicts within its own category.
    const auto editsIn = [&](EditBand band) {
        std::vector<MeshEditNode> edits;
        for (const auto& node : source.meshEdits)
            if (node.band == band) edits.push_back(node);
        return edits;
    };
    const auto editKey = [](const MeshEditNode& node) {
        if (node.editorName.empty()) return std::string();

        switch (node.band) {
        case EditBand::BoneMarkup: return "bonemarkup:" + node.editorName;
        case EditBand::Skeleton: return "skeleton:" + node.editorName;
        case EditBand::Meshes: break;
        }
        return node.editorName;
    };
    const auto remapBlock = [&](MeshEditBlock& block) {
        for (auto& op : block.operations) op.uid = importer.Mapped(op.uid);
        for (auto& op : block.skeletonOperations) op.uid = importer.Mapped(op.uid);
    };
    if (has(PrefabScope::Meshes)) {
        importer.Nodes(merged.meshes, source.meshes, [](const MeshEntry& mesh) { return mesh.edit.name; },
                       [&](MeshEntry& mesh) {
                           mesh.source = importer.Mapped(mesh.source);
                           for (auto& block : mesh.edit.editBlocks) remapBlock(block);
                           for (auto& morph : mesh.edit.morphParams) morph.uid = importer.Mapped(morph.uid);
                           for (auto& simplify : mesh.edit.simplifies) simplify.uid = importer.Mapped(simplify.uid);
                       });
        importer.Nodes(merged.meshEdits, editsIn(EditBand::Meshes), editKey, remapBlock);
    }
    if (has(PrefabScope::ModelGroups))
        importer.Nodes(merged.groups, source.groups, name, [&](ModelGroup& group) {
            for (auto& choice : group.choices) {
                choice.uid = importer.Mapped(choice.uid);
                for (auto& mesh : choice.meshes) mesh = importer.MeshFor(mesh);
            }
        });
    if (has(PrefabScope::TextureGroups)) importer.Nodes(merged.textureGroups, source.textureGroups, name);
    if (has(PrefabScope::MaterialMarkup)) {
        importer.Nodes(merged.materials.directories, source.materials.directories, unnamed);
        importer.Nodes(merged.materials.replaces, source.materials.replaces, unnamed);
    }
    if (has(PrefabScope::Lods)) importer.Nodes(merged.lods, source.lods, name);
    if (has(PrefabScope::Skeleton)) {
        const auto first = merged.bones.size();
        importer.Nodes(merged.bones, source.bones, [](const BoneDefinition& bone) { return bone.bone; },
                       [&](BoneDefinition& bone) { bone.owner = importer.Mapped(bone.owner); });
        AdoptNestedDefinitions(merged, source, node.uid, first);
        importer.Nodes(merged.meshEdits, editsIn(EditBand::Skeleton), editKey, remapBlock);
        // The compiler takes one bind pose, so an enabled node of the merged document keeps the prefab's out.
        importer.Nodes(merged.setBindPoses, source.setBindPoses,
                       [](const SetBindPoseNode&) { return std::string("bindpose"); },
                       [&](SetBindPoseNode& pose) { pose.source = importer.Mapped(pose.source); });
    }
    if (has(PrefabScope::BoneMarkup)) {
        importer.Nodes(merged.boneContents, source.boneContents, unnamed);
        importer.Nodes(merged.boneFlags, source.boneFlags, unnamed);
        importer.Nodes(merged.meshEdits, editsIn(EditBand::BoneMarkup), editKey, remapBlock);
    }
    if (has(PrefabScope::ProceduralBones) || has(PrefabScope::Jigglebones) || has(PrefabScope::IkData)) {
        std::vector<BoneMarkupNode> entries;
        for (const auto& entry : source.boneMarkups)
            if (has(MarkupScope(entry))) entries.push_back(entry);

        // Driver entries of one file chain on a bone, so one only loses to an entry already there or of another kind.
        // A Driver entry and a jigglebone always share a bone.
        const auto driverEntry = [](const BoneMarkupNode& entry) {
            const auto* procedural = std::get_if<ProceduralSettings>(&entry.value);
            return procedural && procedural->mode == ProceduralMode::Driver;
        };
        const auto jiggleEntry = [](const BoneMarkupNode& entry) { return entry.kind() == BoneMarkupKind::Jiggle; };
        const std::size_t before = merged.boneMarkups.size();
        const std::function<bool(const BoneMarkupNode&)> taken = [&](const BoneMarkupNode& entry) {
            for (std::size_t i = 0; i < merged.boneMarkups.size(); ++i) {
                const auto& other = merged.boneMarkups[i];
                if (!other.enabled || entry.bone.empty() || !SameName(other.bone, entry.bone)) continue;

                const bool sharing = (driverEntry(entry) && jiggleEntry(other))
                    || (jiggleEntry(entry) && driverEntry(other));
                if (sharing) continue;
                if (i < before || !driverEntry(entry) || !driverEntry(other)) return true;
            }

            const auto* ik = std::get_if<IkSettings>(&entry.value);
            if (!ik || ik->chain.empty()) return false;
            return std::ranges::any_of(merged.boneMarkups, [&](const BoneMarkupNode& other) {
                const auto* otherIk = std::get_if<IkSettings>(&other.value);
                return other.enabled && otherIk && SameName(otherIk->chain, ik->chain);
            });
        };
        const auto unnamedEntry = [](const BoneMarkupNode&) { return std::string(); };
        importer.Nodes(merged.boneMarkups, entries, unnamedEntry, [](BoneMarkupNode&) {}, taken);
    }
    if (has(PrefabScope::Jigglebones)) {
        importer.Nodes(merged.jiggleChainOptimizers, source.jiggleChainOptimizers, unnamed);
        importer.Nodes(merged.softChains, source.softChains, [](const SoftChainNode& chain) { return chain.firstRoot(); });
    }
    if (has(PrefabScope::Attachments))
        importer.Nodes(merged.attachments, source.attachments,
                       [](const Attachment& attachment) { return attachment.declare ? std::string() : attachment.name; });
    if (has(PrefabScope::Eyeballs)) {
        importer.Nodes(merged.eyeballs, source.eyeballs, name);
        importer.Nodes(merged.eyelids, source.eyelids, name);
        importer.Nodes(merged.setFlexes, source.setFlexes, unnamed);
        importer.Nodes(merged.cloneMorphs, source.cloneMorphs, name);
    }
    if (has(PrefabScope::Hitboxes))
        importer.Nodes(merged.hitboxSets, source.hitboxSets, name, [&](HitboxSet& set) {
            for (auto& box : set.boxes) box.uid = importer.Mapped(box.uid);
        });
    if (has(PrefabScope::Physics) || has(PrefabScope::PhysicsShapes)) {
        std::vector<PhysicsNode> entries;
        for (const auto& entry : source.physicsNodes)
            if (has(entry.isShape() ? PrefabScope::PhysicsShapes : PrefabScope::Physics)) entries.push_back(entry);

        // Both categories share this list, and a name only conflicts within its own category.
        const auto key = [](const PhysicsNode& entry) {
            return entry.name.empty() ? std::string() : (entry.isShape() ? "shape:" : "node:") + entry.name;
        };
        importer.Nodes(merged.physicsNodes, entries, key, [&](PhysicsNode& entry) {
            if (auto* shape = std::get_if<PhysicsShape>(&entry.value)) shape->source = importer.Mapped(shape->source);
        });
    }

    if (has(PrefabScope::GameData))
        importer.Nodes(merged.firstPersonLegs, source.firstPersonLegs, [](const FirstPersonLegsNode& node) { return node.model; });

    // The file's own Assembly prefabs are already merged into it; its DMX prefabs come along.
    if (scope == PrefabScope::All) {
        std::vector<PrefabNode> dmx;
        for (const auto& entry : source.prefabs)
            if (entry.kind != PrefabKind::Assembly) dmx.push_back(entry);
        importer.Nodes(merged.prefabs, dmx, name, [&](PrefabNode& entry) { entry.source = importer.Mapped(entry.source); });
    }
    return importer.Taken();
}

// Whether a Subgraph, or one inside it, holds an Animation Out.
bool HoldsOut(const Document& document, Uid graph)
{
    return std::ranges::any_of(document.animNodes, [&](const AnimNode& node) {
        if (node.graph != graph) return false;
        return node.type == AnimNodeType::Out || (node.type == AnimNodeType::Subgraph && HoldsOut(document, node.uid));
    });
}

// The root Out slots, which number the Outs a Prefab Out replaces.
std::vector<Uid> AnimOutSlots(const Document& document)
{
    std::vector<Uid> outs;
    for (const auto& node : document.animNodes) {
        const bool slot = node.type == AnimNodeType::Out || (node.type == AnimNodeType::Subgraph && HoldsOut(document, node.uid));
        if (!node.graph && slot) outs.push_back(node.uid);
    }
    return outs;
}

void ImportAnimOut(Document& merged, const AnimNode& node, const Document& source, PrefabResult& out)
{
    const auto mapped = [&](Uid uid) { return uid ? ImportedNodeUid(node.uid, uid) : 0; };
    const auto outs = AnimOutSlots(source);

    std::vector<AnimNode> copies;
    for (const auto& entry : source.animNodes) {
        auto copy = entry;
        copy.uid = mapped(entry.uid);
        copy.clip.source = mapped(entry.clip.source);
        // The prefab's root graph is the graph the Prefab Out sits in.
        copy.graph = entry.graph ? mapped(entry.graph) : node.graph;
        copy.parent = mapped(entry.parent);
        copies.push_back(std::move(copy));
    }
    std::vector<AnimLink> links;
    std::set<std::pair<Uid, int>> modelInputs;
    for (const auto& link : source.animLinks) {
        links.push_back({mapped(link.from), mapped(link.to), link.fromSocket, link.toSocket});
        if (animLinkKind(source, link) == AnimSocket::Model) modelInputs.insert({mapped(link.to), link.toSocket});
    }

    // Input i replaces the sequences of the prefab's Out prefabOuts[i]; its Include Models stay.
    for (std::size_t input = 0; input < node.prefabOuts.size(); ++input) {
        const int number = node.prefabOuts[input];
        std::vector<AnimLink> replacing;
        for (const auto& link : merged.animLinks)
            if (link.to == node.uid && link.toSocket == int(input)) replacing.push_back(link);
        if (replacing.empty()) continue;
        if (std::ranges::find(node.prefabOuts.begin(), node.prefabOuts.begin() + std::ptrdiff_t(input), number) !=
            node.prefabOuts.begin() + std::ptrdiff_t(input)) {
            out.problems.push_back("Prefab Out: two inputs replace Out " + std::to_string(number) + "; only the first applies.");
            continue;
        }

        if (number < 1 || std::size_t(number) > outs.size()) {
            out.problems.push_back("Prefab Out: the prefab has no Animation Out " + std::to_string(number) + ".");
            continue;
        }

        const Uid original = outs[std::size_t(number - 1)];
        const auto* slot = source.findAnimNode(original);
        if (!slot || slot->type == AnimNodeType::Subgraph) {
            out.problems.push_back("Prefab Out: Out " + std::to_string(number) + " is a Subgraph, which cannot be replaced.");
            continue;
        }

        const Uid target = mapped(original);
        std::erase_if(links, [&](const AnimLink& link) {
            return link.to == target && !modelInputs.contains({link.to, link.toSocket});
        });
        int socket = 1 << 20;
        for (const auto& link : replacing) links.push_back({link.from, target, link.fromSocket, socket++});
    }

    std::erase_if(merged.animLinks, [&](const AnimLink& link) { return link.to == node.uid || link.from == node.uid; });
    merged.animLinks.insert(merged.animLinks.end(), links.begin(), links.end());

    // The prefab's Outs take this node's place in the Out order; everything else follows the graph.
    std::vector<AnimNode> placed, rest;
    for (auto& copy : copies) {
        const bool slot = copy.graph == node.graph && (copy.type == AnimNodeType::Out || copy.type == AnimNodeType::Subgraph);
        (slot ? placed : rest).push_back(std::move(copy));
    }
    const auto at = std::ranges::find(merged.animNodes, node.uid, &AnimNode::uid);
    const auto index = at - merged.animNodes.begin();
    merged.animNodes.erase(at);
    merged.animNodes.insert(merged.animNodes.begin() + index, std::make_move_iterator(placed.begin()),
                            std::make_move_iterator(placed.end()));
    merged.animNodes.insert(merged.animNodes.end(), std::make_move_iterator(rest.begin()), std::make_move_iterator(rest.end()));

    for (const auto& parameter : source.poseParameters) {
        const bool taken = std::ranges::any_of(merged.poseParameters, [&](const AnimPoseParameter& other) {
            return SameName(other.name, parameter.name);
        });
        if (taken) continue;

        auto copy = parameter;
        copy.uid = mapped(parameter.uid);
        merged.poseParameters.push_back(std::move(copy));
    }
}

// The splits and wrinkle scales of `source`; an entry already there for the morph wins.
void ImportMorphSettings(Document& merged, const Document& source, bool withMeshes)
{
    const auto import = [&](auto& target, const auto& from) {
        for (const auto& entry : from) {
            if (std::ranges::any_of(target, [&](const auto& other) { return SameName(other.morph, entry.morph); })) continue;

            auto copy = entry;
            copy.imported = withMeshes;
            target.push_back(std::move(copy));
        }
    };
    import(merged.flexSplits, source.flexSplits);
    import(merged.flexWrinkles, source.flexWrinkles);
}

void ImportFlex(Document& merged, const FlexNode& node, const Document& source)
{
    const auto mapped = [&](Uid uid) { return uid ? ImportedNodeUid(node.uid, uid) : 0; };
    const auto local = [&](FlexNodeType type, const std::string& name) -> const FlexNode* {
        const auto found = std::ranges::find_if(merged.flexNodes, [&](const FlexNode& other) {
            return other.type == type && !other.muted && other.uid != node.uid && SameName(other.name, name);
        });
        return found == merged.flexNodes.end() ? nullptr : &*found;
    };

    // A local controller of the same name drives the prefab's rules in place of its own.
    std::map<Uid, Uid> redirected;
    std::set<Uid> dropped;
    std::vector<FlexNode> copies;
    for (const auto& entry : source.flexNodes) {
        if (entry.type == FlexNodeType::Controller) {
            if (const auto* controller = local(FlexNodeType::Controller, entry.name)) {
                redirected[entry.uid] = controller->uid;
                continue;
            }
        }
        if ((entry.type == FlexNodeType::FlexOutput || entry.type == FlexNodeType::LocalVar) && local(entry.type, entry.name)) {
            dropped.insert(entry.uid);
            continue;
        }

        auto copy = entry;
        copy.uid = mapped(entry.uid);
        copy.parent = mapped(entry.parent);

        // Portal labels stay inside their own graph, so the merged copies carry the prefab node in theirs.
        const bool portal = copy.type == FlexNodeType::PortalSend || copy.type == FlexNodeType::PortalReceive;
        if (portal && !copy.name.empty()) copy.name += '\x1f' + std::to_string(node.uid);

        copies.push_back(std::move(copy));
    }

    std::vector<FlexLink> links;
    for (const auto& link : source.flexLinks) {
        if (dropped.contains(link.from) || dropped.contains(link.to) || redirected.contains(link.to)) continue;

        const auto from = redirected.find(link.from);
        const Uid fromUid = from != redirected.end() ? from->second : mapped(link.from);
        int fromSocket = link.fromSocket;
        if (from != redirected.end()) {
            const auto* controller = merged.findFlexNode(fromUid);
            if (controller && !controller->stereo) fromSocket = 0;
        }
        links.push_back({fromUid, mapped(link.to), fromSocket, link.toSocket});
    }

    std::erase_if(merged.flexLinks, [&](const FlexLink& link) { return link.from == node.uid || link.to == node.uid; });
    std::erase_if(merged.flexNodes, [&](const FlexNode& entry) { return entry.uid == node.uid; });
    merged.flexNodes.insert(merged.flexNodes.end(), copies.begin(), copies.end());
    merged.flexLinks.insert(merged.flexLinks.end(), links.begin(), links.end());

    for (const auto& variable : source.flexLocalVars)
        if (std::ranges::none_of(merged.flexLocalVars, [&](const std::string& other) { return SameName(other, variable); }))
            merged.flexLocalVars.push_back(variable);
    ImportMorphSettings(merged, source, false);
}

std::filesystem::path ResolvePath(const std::string& stored, const std::filesystem::path& folder)
{
    const auto path = std::filesystem::path(std::u8string(stored.begin(), stored.end()));
    if (stored.empty() || path.has_root_name() || path.has_root_directory()) return {};
    return (std::filesystem::absolute(folder) / path).lexically_normal();
}

bool Merge(Document& document, const std::filesystem::path& ownPath, std::vector<std::filesystem::path> chain,
           PrefabResult& out);

// The bands top to bottom with the Prefabs band last; within a band the order its rows are drawn in (Studio
// assemblyPrefabOrder).
std::vector<const PrefabNode*> PrefabOrder(const Document& document)
{
    std::vector<const PrefabNode*> order;
    const auto add = [&](Band band, bool all) {
        for (const auto& row : BandRows(document, band)) {
            if (row.type != RowType::Prefab) continue;

            const auto prefab = std::ranges::find(document.prefabs, row.uid, &PrefabNode::uid);
            if (prefab == document.prefabs.end() || prefab->kind != PrefabKind::Assembly) continue;
            if ((prefab->scope == PrefabScope::All) == all) order.push_back(&*prefab);
        }
    };
    for (auto scope = std::uint32_t(PrefabScope::Meshes); scope <= kPrefabScopeLast; ++scope)
        add(ScopeBand(PrefabScope(scope)), false);
    add(Band::Prefabs, true);
    return order;
}

// The prefab file a node names, merged with its own prefabs; null after a problem naming the node.
std::shared_ptr<const Document> LoadPrefab(const std::string& label, const std::string& stored, const std::filesystem::path& ownPath,
                                     const std::vector<std::filesystem::path>& chain, PrefabResult& out)
{
    const auto problem = [&](const std::string& text) { out.problems.push_back(label + ": " + text); };
    if (stored.empty()) {
        problem("choose the prefab file.");
        return {};
    }

    const auto path = ResolvePath(stored, ownPath.parent_path());
    if (path.empty()) {
        problem("the path " + Quoted(stored) + " is not relative to this file.");
        return {};
    }
    if (std::ranges::find(out.files, path) == out.files.end()) out.files.push_back(path);
    if (std::ranges::find(chain, path) != chain.end()) {
        problem("it imports itself through its prefabs.");
        return {};
    }
    if (chain.size() > limits::kMaxPrefabDepth) {
        problem("prefabs nest more than " + std::to_string(limits::kMaxPrefabDepth) + " files deep.");
        return {};
    }
    std::error_code missing;
    if (!std::filesystem::is_regular_file(path, missing)) {
        problem("the file " + Utf8(path.filename()) + " is missing.");
        return {};
    }

    auto document = std::make_shared<Document>();
    try {
        *document = LoadDocument(path.string());
    } catch (const std::exception& error) {
        problem(error.what());
        return {};
    }

    PrefabResult nested;
    auto within = chain;
    within.push_back(path);
    Merge(*document, path, std::move(within), nested);
    for (const auto& text : nested.problems) problem(text);
    for (const auto& file : nested.files)
        if (std::ranges::find(out.files, file) == out.files.end()) out.files.push_back(file);
    return document;
}

std::string PrefabLabel(const PrefabNode& node)
{
    return node.name.empty() ? "Prefab" : "Prefab " + Quoted(node.name);
}

// The rows of a prefab file's band as merged rows: a row the import took keeps its place, the rows under one it did
// not take go to its spot (Studio importedRows).
std::vector<OutlineItem> ImportedRows(const std::vector<OutlineItem>& items, const std::set<Uid>& taken, Uid prefab)
{
    std::vector<OutlineItem> rows;
    for (const auto& item : items) {
        auto children = ImportedRows(item.children, taken, prefab);
        if (taken.contains(item.row.uid)) {
            rows.push_back({{item.row.type, ImportedNodeUid(prefab, item.row.uid)}, std::move(children)});
            continue;
        }
        rows.insert(rows.end(), std::make_move_iterator(children.begin()), std::make_move_iterator(children.end()));
    }
    return rows;
}

// Where an import's rows go in the merged tree, band by band.
enum class ImportSpot { First, AfterNode, Last };

// Finds `row` and the list holding it.
std::vector<OutlineItem>* ListHolding(std::vector<OutlineItem>& items, const RowRef& row, std::size_t& index)
{
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (items[i].row == row) {
            index = i;
            return &items;
        }
        if (auto* found = ListHolding(items[i].children, row, index)) return found;
    }
    return nullptr;
}

// Puts the rows an import took into the merged tree: a band prefab's after its own row, a Prefabs band one's before or
// after every other row of each band, an inherited category's after the local rows (Studio graftImport).
void GraftImport(Document& merged, const Document& source, const PrefabNode& prefab, const std::set<Uid>& taken,
                 ImportSpot spot, std::array<std::size_t, kBandCount>& firsts)
{
    for (std::size_t band = 0; band < kBandCount; ++band) {
        if (prefab.scope != PrefabScope::All && ScopeBand(prefab.scope) != Band(band)) continue;

        auto rows = ImportedRows(source.outline[band], taken, prefab.uid);
        if (rows.empty()) continue;

        auto* list = &merged.outline[band];
        std::size_t at = list->size();
        if (spot == ImportSpot::First) {
            at = firsts[band];
            firsts[band] += rows.size();
        } else if (spot == ImportSpot::AfterNode) {
            std::size_t index = 0;
            if (auto* holder = ListHolding(merged.outline[band], {RowType::Prefab, prefab.uid}, index)) {
                list = holder;
                at = index + 1;
            }
        }
        list->insert(list->begin() + std::ptrdiff_t(at), std::make_move_iterator(rows.begin()),
                     std::make_move_iterator(rows.end()));
    }
}

// An imported definition whose owner a local one beat goes under that local definition (Studio nestAdopted).
void NestAdopted(Document& merged, std::size_t first)
{
    for (auto i = first; i < merged.bones.size(); ++i) {
        const RowRef row{RowType::BoneDefinition, merged.bones[i].uid};
        const Uid owner = merged.bones[i].owner;
        if (!owner) continue;

        std::vector<OutlineItem>* list = nullptr;
        std::size_t index = 0;
        for (auto& band : merged.outline)
            if ((list = ListHolding(band, row, index))) break;
        if (!list) continue;

        // The nearest row above it that is no folder.
        const auto holder = [&]() -> std::optional<RowRef> {
            std::optional<RowRef> found;
            const auto walk = [&](const auto& self, const std::vector<OutlineItem>& items, const RowRef* above) -> void {
                for (const auto& item : items) {
                    if (item.row == row && above) found = *above;
                    self(self, item.children, item.row.type == RowType::Folder ? above : &item.row);
                }
            };
            for (const auto& items : merged.outline) walk(walk, items, nullptr);
            return found;
        }();
        if (holder == RowRef{RowType::BoneDefinition, owner}) continue;

        auto item = std::move((*list)[index]);
        list->erase(list->begin() + std::ptrdiff_t(index));
        for (auto& band : merged.outline) {
            std::size_t at = 0;
            if (auto* holder = ListHolding(band, {RowType::BoneDefinition, owner}, at)) {
                (*holder)[at].children.push_back(std::move(item));
                break;
            }
        }
    }
}

bool Merge(Document& document, const std::filesystem::path& ownPath, std::vector<std::filesystem::path> chain,
           PrefabResult& out)
{
    const Document local = document;
    const std::size_t before = out.problems.size();

    std::vector<std::pair<const PrefabNode*, std::shared_ptr<const Document>>> files;
    for (const auto* prefab : PrefabOrder(local)) {
        const auto& node = *prefab;
        if (!node.imports()) continue;

        if (auto file = LoadPrefab(PrefabLabel(node), node.path, ownPath, chain, out)) files.emplace_back(prefab, std::move(file));
    }

    // A category inherits only from an enabled Assembly prefab whose file was read; otherwise it keeps its own values.
    std::array<std::shared_ptr<const Document>, kInheritCategoryCount> inherited;
    for (std::size_t category = 0; category < kInheritCategoryCount; ++category) {
        const Uid uid = local.inherits[category].prefab;
        const auto found = std::ranges::find_if(files, [&](const auto& entry) { return uid && entry.first->uid == uid; });
        if (found != files.end()) inherited[category] = found->second;
    }

    // Imports merge by appending, which decides who wins a name; their rows then go into the merged tree.
    std::array<std::size_t, kBandCount> firsts{};
    const auto import = [&](const PrefabNode& prefab, const std::shared_ptr<const Document>& file, ImportSpot spot) {
        const auto bones = document.bones.size();
        const auto taken = ImportOutliner(document, *file, prefab);
        InheritSources(document, prefab.uid, file);
        GraftImport(document, *file, prefab, taken, spot, firsts);
        NestAdopted(document, bones);
        if (prefab.scope == PrefabScope::All || prefab.scope == PrefabScope::Meshes) ImportMorphSettings(document, *file, true);
    };

    // Inherited categories merge in band order, ahead of every band's own prefabs. A prefab node whose own scope
    // covers the category imports its nodes itself.
    for (auto scope = std::uint32_t(PrefabScope::Meshes); scope <= kPrefabScopeLast; ++scope) {
        const auto category = InheritCategoryOf(PrefabScope(scope));
        if (!category || !inherited[std::size_t(*category)]) continue;

        const Uid uid = local.inherits[std::size_t(*category)].prefab;
        const auto found = std::ranges::find_if(files, [&](const auto& entry) { return entry.first->uid == uid; });
        const PrefabNode& node = *found->first;
        if (node.scope == PrefabScope::All || node.scope == PrefabScope(scope)) continue;

        PrefabNode scoped = node;
        scoped.scope = PrefabScope(scope);
        // Inherited nodes follow every local node of their category.
        import(scoped, found->second, ImportSpot::Last);
    }
    for (const auto& [prefab, file] : files) {
        const auto spot = prefab->scope != PrefabScope::All             ? ImportSpot::AfterNode
                          : prefab->importType == PrefabImportType::First ? ImportSpot::First
                                                                          : ImportSpot::Last;
        import(*prefab, file, spot);
    }

    for (std::size_t category = 0; category < kInheritCategoryCount; ++category)
        if (const auto& file = inherited[category]) ApplyInheritance(document, *file, InheritCategory(category));

    for (const auto& node : local.animNodes) {
        if (node.type != AnimNodeType::PrefabOut) continue;

        auto file = node.muted ? nullptr : LoadPrefab("Prefab Out", node.name, ownPath, chain, out);
        if (!file) {
            std::erase_if(document.animLinks, [&](const AnimLink& link) { return link.to == node.uid || link.from == node.uid; });
            std::erase_if(document.animNodes, [&](const AnimNode& entry) { return entry.uid == node.uid; });
            continue;
        }
        ImportAnimOut(document, node, *file, out);
        InheritSources(document, node.uid, std::move(file));
    }

    for (const auto& node : local.flexNodes) {
        if (node.type != FlexNodeType::Prefab) continue;

        auto file = node.muted ? nullptr : LoadPrefab("Prefab Flex", node.name, ownPath, chain, out);
        if (!file) {
            std::erase_if(document.flexLinks, [&](const FlexLink& link) { return link.to == node.uid || link.from == node.uid; });
            std::erase_if(document.flexNodes, [&](const FlexNode& entry) { return entry.uid == node.uid; });
            continue;
        }
        ImportFlex(document, node, *file);
    }

    // A switch stays stored when the prefab no longer holds its node. Those of a prefab's own prefabs are not judged.
    for (const auto& entry : local.importedSwitches) {
        const auto file = std::ranges::find_if(files, [&](const auto& loaded) { return loaded.first->uid == entry.prefab; });
        if (chain.size() > 1 || file == files.end()) continue;

        bool held = false;
        VisitOutline(*file->second, [&](const OutlineItem& item, Band, const OutlineItem*) {
            held = held || item.row.uid == entry.original;
        });
        if (!held)
            out.warnings.push_back(PrefabLabel(*file->first) + ": a node " + (entry.enabled ? "enabled" : "disabled") +
                                   " in this file is no longer in the prefab");
    }

    ApplyOutline(document);
    return out.problems.size() == before;
}

} // namespace

bool IsPrefabPath(const std::filesystem::path& path)
{
    const auto extension = path.extension().generic_u8string();
    return SameName(std::string(extension.begin(), extension.end()), ".mdlasm_prefab");
}

Uid ImportedNodeUid(Uid prefab, Uid original)
{
    const auto mix = [](std::uint64_t value) {
        value += 0x9E3779B97F4A7C15ull;
        value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ull;
        value = (value ^ (value >> 27)) * 0x94D049BB133111EBull;
        return value ^ (value >> 31);
    };
    const Uid uid = mix(prefab ^ mix(original));
    return uid ? uid : 1;
}

std::vector<Uid> MeshOrder(const Document& document)
{
    std::vector<Uid> order;
    for (const auto& row : BandRows(document, Band::Meshes))
        if (row.type == RowType::Mesh || row.type == RowType::MeshBandEdit) order.push_back(row.uid);
    return order;
}

std::vector<const MeshEditNode*> EverySourceEdits(const Document& document)
{
    std::vector<const MeshEditNode*> edits;
    for (const Band band : {Band::Skeleton, Band::BoneMarkup}) {
        for (const auto& row : BandRows(document, band)) {
            if (row.type != RowType::MeshBandEdit) continue;

            if (const auto* node = document.findMeshEdit(row.uid); node && node->skeleton) edits.push_back(node);
        }
    }
    return edits;
}

PrefabResult MergePrefabs(Document& document, const std::filesystem::path& ownPath)
{
    PrefabResult result;
    const auto own = std::filesystem::absolute(ownPath).lexically_normal();
    Merge(document, own, {own}, result);
    return result;
}

} // namespace pulse::mdlasm
