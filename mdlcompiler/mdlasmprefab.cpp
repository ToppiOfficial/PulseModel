// mdlasmprefab.cpp - Assembly prefab merge; the rules are in mdlasmprefab.h.

#include "mdlasmprefab.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <functional>
#include <map>
#include <set>
#include <string_view>
#include <system_error>
#include <type_traits>

namespace pulse::mdlasm {
namespace {

constexpr std::size_t kMaxDepth = 8;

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

template<class Node>
Uid FolderOf(const Node& node)
{
    if constexpr (requires { node.folder; }) return node.folder;
    else return 0;
}

// Imports one prefab file's nodes into the merged document for one local prefab node.
class Importer
{
public:
    Importer(Document& merged, const Document& source, Uid prefab) : merged_(merged), source_(source), prefab_(prefab) {}

    Uid Mapped(Uid uid) const { return uid ? ImportedNodeUid(prefab_, uid) : 0; }

    void Folders(PrefabScope scope)
    {
        const auto inScope = [&](FolderKind kind) { return scope == PrefabScope::All || PrefabFolderKind(scope) == kind; };

        std::vector<Uid> beaten;
        for (const auto& folder : source_.folders) {
            if (!inScope(folder.kind)) continue;

            const bool taken = std::ranges::any_of(merged_.folders, [&](const Folder& other) {
                return other.kind == folder.kind && merged_.folderActive(other.uid) && SameName(other.name, folder.name);
            });
            if (taken) beaten.push_back(folder.uid);
        }
        for (const auto& folder : source_.folders)
            if (std::ranges::any_of(beaten, [&](Uid top) { return source_.folderWithin(folder.uid, top); }))
                dropped_.insert(folder.uid);

        for (const auto& folder : source_.folders) {
            if (!inScope(folder.kind) || dropped_.contains(folder.uid)) continue;

            auto copy = folder;
            copy.uid = Mapped(folder.uid);
            copy.parent = Mapped(folder.parent);
            merged_.folders.push_back(std::move(copy));
        }
    }

    // `key` is the conflict name, empty for a node that never conflicts; `beaten` adds conflicts of its own.
    template<class Node, class Key, class Adjust>
    void Nodes(std::vector<Node>& target, const std::vector<Node>& from, Key key, Adjust adjust,
               const std::type_identity_t<std::function<bool(const Node&)>>& beaten = {})
    {
        for (const auto& node : from) {
            if (dropped_.contains(FolderOf(node))) continue;

            const std::string name = key(node);
            const bool taken = !name.empty() && std::ranges::any_of(target, [&](const Node& other) {
                return other.enabled && SameName(key(other), name);
            });
            if (taken || (beaten && beaten(node))) continue;

            auto copy = node;
            copy.uid = Mapped(node.uid);
            if constexpr (requires { copy.folder; }) copy.folder = Mapped(node.folder);
            adjust(copy);
            target.push_back(std::move(copy));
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
    Document& merged_;
    const Document& source_;
    Uid prefab_;
    std::set<Uid> dropped_;
};

void ImportDefinition(Document& merged, const Document& source)
{
    auto& local = merged.definition;
    const auto& from = source.definition;

    if ((!local.eyeEnabled || !local.eyeActive) && from.eyeEnabled && from.eyeActive) {
        local.eyeEnabled = true;
        local.eyeActive = true;
        local.eyePosition = from.eyePosition;
        local.eyeAutoHeight = from.eyeAutoHeight;
        local.eyeMaxDeflection = from.eyeMaxDeflection;
        local.eyeEditorName = from.eyeEditorName;
    }
    if ((!local.render.present || !local.render.active) && from.render.present && from.render.active) local.render = from.render;
    if ((!local.bboxPresent || !local.bboxSet) && from.bboxPresent && from.bboxSet) {
        local.bboxPresent = local.bboxSet = true;
        local.bbox[0] = from.bbox[0];
        local.bbox[1] = from.bbox[1];
    }
    if ((!local.cboxPresent || !local.cboxSet) && from.cboxPresent && from.cboxSet) {
        local.cboxPresent = local.cboxSet = true;
        local.cbox[0] = from.cbox[0];
        local.cbox[1] = from.cbox[1];
    }
    if ((!local.illumPresent || !local.illumSet) && from.illumPresent && from.illumSet) {
        local.illumPresent = local.illumSet = true;
        local.illum = from.illum;
        local.illumBone = from.illumBone;
    }
}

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

void ImportOutliner(Document& merged, const Document& source, const PrefabNode& node)
{
    Importer importer(merged, source, node.uid);
    const auto scope = node.scope;
    const auto has = [&](PrefabScope category) { return scope == PrefabScope::All || scope == category; };
    const auto name = [](const auto& entry) { return entry.name; };
    const auto unnamed = [](const auto&) { return std::string(); };

    importer.Folders(scope);
    if (scope == PrefabScope::All) ImportDefinition(merged, source);

    if (has(PrefabScope::Meshes))
        importer.Nodes(merged.meshes, source.meshes, [](const MeshEntry& mesh) { return mesh.edit.name; },
                       [&](MeshEntry& mesh) { mesh.source = importer.Mapped(mesh.source); });
    if (has(PrefabScope::ModelGroups))
        importer.Nodes(merged.groups, source.groups, name, [&](ModelGroup& group) {
            for (auto& choice : group.choices)
                for (auto& mesh : choice.meshes) mesh = importer.MeshFor(mesh);
        });
    if (has(PrefabScope::TextureGroups)) importer.Nodes(merged.textureGroups, source.textureGroups, name);
    if (has(PrefabScope::MaterialMarkup)) {
        importer.Nodes(merged.materials.directories, source.materials.directories, unnamed);
        importer.Nodes(merged.materials.renames, source.materials.renames, unnamed);
        importer.Nodes(merged.materials.collapses, source.materials.collapses, unnamed);
    }
    if (has(PrefabScope::Lods)) importer.Nodes(merged.lods, source.lods, name);
    if (has(PrefabScope::Skeleton)) {
        importer.Nodes(merged.bones, source.bones, [](const BoneDefinition& bone) { return bone.bone; });
        importer.Nodes(merged.realigns, source.realigns, name);
        importer.Nodes(merged.hierarchies, source.hierarchies, unnamed);
    }
    if (has(PrefabScope::BoneMarkup)) importer.Nodes(merged.boneContents, source.boneContents, unnamed);
    if (has(PrefabScope::ProceduralBones) || has(PrefabScope::Jigglebones) || has(PrefabScope::IkData)) {
        std::vector<BoneMarkupNode> entries;
        for (const auto& entry : source.boneMarkups)
            if (has(MarkupScope(entry))) entries.push_back(entry);

        const std::function<bool(const BoneMarkupNode&)> chainTaken = [&](const BoneMarkupNode& entry) {
            const auto* ik = std::get_if<IkSettings>(&entry.value);
            if (!ik || ik->chain.empty()) return false;
            return std::ranges::any_of(merged.boneMarkups, [&](const BoneMarkupNode& other) {
                const auto* otherIk = std::get_if<IkSettings>(&other.value);
                return other.enabled && otherIk && SameName(otherIk->chain, ik->chain);
            });
        };
        importer.Nodes(merged.boneMarkups, entries, [](const BoneMarkupNode& entry) { return entry.bone; },
                       [](BoneMarkupNode&) {}, chainTaken);
    }
    if (has(PrefabScope::Attachments))
        importer.Nodes(merged.attachments, source.attachments,
                       [](const Attachment& attachment) { return attachment.declare ? std::string() : attachment.name; });
    if (has(PrefabScope::Eyeballs)) {
        importer.Nodes(merged.eyeballs, source.eyeballs, name);
        importer.Nodes(merged.eyelids, source.eyelids, name);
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

    // The file's own Assembly prefabs are already merged into it; its DMX prefabs come along.
    if (scope == PrefabScope::All) {
        std::vector<PrefabNode> dmx;
        for (const auto& entry : source.prefabs)
            if (entry.kind != PrefabKind::Assembly) dmx.push_back(entry);
        importer.Nodes(merged.prefabs, dmx, name, [&](PrefabNode& entry) { entry.source = importer.Mapped(entry.source); });
    }
}

std::vector<Uid> AnimOuts(const Document& document)
{
    std::vector<Uid> outs;
    for (const auto& node : document.animNodes)
        if (node.type == AnimNodeType::Out) outs.push_back(node.uid);
    return outs;
}

void ImportAnimOut(Document& merged, const AnimNode& node, const Document& source, PrefabResult& out)
{
    const auto mapped = [&](Uid uid) { return uid ? ImportedNodeUid(node.uid, uid) : 0; };
    const auto outs = AnimOuts(source);

    std::vector<AnimNode> copies;
    for (const auto& entry : source.animNodes) {
        auto copy = entry;
        copy.uid = mapped(entry.uid);
        copy.clip.source = mapped(entry.clip.source);
        copies.push_back(std::move(copy));
    }
    std::vector<AnimLink> links;
    for (const auto& link : source.animLinks)
        links.push_back({mapped(link.from), mapped(link.to), link.fromSocket, link.toSocket});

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

        const Uid target = mapped(outs[std::size_t(number - 1)]);
        std::erase_if(links, [&](const AnimLink& link) {
            if (link.to != target) return false;

            const auto copy = std::ranges::find(copies, link.from, &AnimNode::uid);
            return copy == copies.end() || copy->type != AnimNodeType::IncludeModel;
        });
        int socket = 1 << 20;
        for (const auto& link : replacing) links.push_back({link.from, target, link.fromSocket, socket++});
    }

    std::erase_if(merged.animLinks, [&](const AnimLink& link) { return link.to == node.uid || link.from == node.uid; });
    merged.animLinks.insert(merged.animLinks.end(), links.begin(), links.end());

    // The prefab's Outs take this node's place in the Out order; everything else follows the graph.
    std::vector<AnimNode> placed, rest;
    for (auto& copy : copies) (copy.type == AnimNodeType::Out ? placed : rest).push_back(std::move(copy));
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
    for (const auto& wrinkle : source.flexWrinkles)
        if (std::ranges::none_of(merged.flexWrinkles, [&](const FlexWrinkle& other) { return SameName(other.morph, wrinkle.morph); }))
            merged.flexWrinkles.push_back(wrinkle);
    for (const auto& split : source.flexSplits)
        if (std::ranges::none_of(merged.flexSplits, [&](const FlexSplit& other) { return SameName(other.morph, split.morph); }))
            merged.flexSplits.push_back(split);
}

std::filesystem::path ResolvePath(const std::string& stored, const std::filesystem::path& folder)
{
    const auto path = std::filesystem::path(std::u8string(stored.begin(), stored.end()));
    if (stored.empty() || path.has_root_name() || path.has_root_directory()) return {};
    return (std::filesystem::absolute(folder) / path).lexically_normal();
}

bool Merge(Document& document, const std::filesystem::path& ownPath, std::vector<std::filesystem::path> chain,
           PrefabResult& out);

// The nodes of one folder parent in the order the Outliner lists them (Studio visitFolderMembers).
std::vector<Uid> FolderMembers(const Document& document, FolderKind kind, Uid parent)
{
    std::vector<Uid> members;
    const auto add = [&](const auto& nodes, FolderKind nodesKind) {
        if (nodesKind != kind) return;
        for (const auto& node : nodes)
            if (node.folder == parent) members.push_back(node.uid);
    };
    add(document.meshes, FolderKind::Mesh);
    add(document.groups, FolderKind::ModelGroup);
    add(document.textureGroups, FolderKind::TextureGroup);
    add(document.bones, FolderKind::BoneDefinition);
    add(document.realigns, FolderKind::BoneDefinition);
    add(document.hierarchies, FolderKind::BoneDefinition);
    add(document.boneContents, FolderKind::BoneMarkup);
    add(document.attachments, FolderKind::Attachment);
    add(document.hitboxSets, FolderKind::HitboxSet);
    for (const auto& node : document.physicsNodes)
        if (PhysicsFolderKind(node) == kind && node.folder == parent) members.push_back(node.uid);
    for (const auto& node : document.boneMarkups)
        if (MarkupFolderKind(node) == kind && node.folder == parent) members.push_back(node.uid);
    for (const auto& node : document.prefabs)
        if (node.kind == PrefabKind::Assembly && PrefabFolderKind(node.scope) == kind && node.folder == parent)
            members.push_back(node.uid);
    return members;
}

void PrefabsUnder(const Document& document, FolderKind kind, Uid parent, std::vector<const PrefabNode*>& out)
{
    const auto members = FolderMembers(document, kind, parent);
    std::vector<const Folder*> folders;
    for (const auto& folder : document.folders)
        if (folder.kind == kind && folder.parent == parent) folders.push_back(&folder);
    const auto position = [&](const Folder* folder) { return std::min<std::size_t>(folder->position, members.size()); };
    std::ranges::stable_sort(folders, {}, position);

    auto next = folders.begin();
    for (std::size_t i = 0; i <= members.size(); ++i) {
        for (; next != folders.end() && position(*next) <= i; ++next) PrefabsUnder(document, kind, (*next)->uid, out);
        if (i == members.size()) break;

        const auto prefab = std::ranges::find(document.prefabs, members[i], &PrefabNode::uid);
        if (prefab != document.prefabs.end()) out.push_back(&*prefab);
    }
}

// The bands top to bottom with the Prefabs band last; within a band the order its rows are drawn in.
std::vector<const PrefabNode*> PrefabOrder(const Document& document)
{
    std::vector<const PrefabNode*> order;
    for (auto scope = std::uint32_t(PrefabScope::Meshes); scope <= kPrefabScopeLast; ++scope) {
        if (const auto kind = PrefabFolderKind(PrefabScope(scope))) {
            PrefabsUnder(document, *kind, 0, order);
            continue;
        }
        for (const auto& node : document.prefabs)
            if (node.kind == PrefabKind::Assembly && node.scope == PrefabScope(scope)) order.push_back(&node);
    }
    for (const auto& node : document.prefabs)
        if (node.kind == PrefabKind::Assembly && node.scope == PrefabScope::All) order.push_back(&node);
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
    if (chain.size() > kMaxDepth) {
        problem("prefabs nest more than " + std::to_string(kMaxDepth) + " files deep.");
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
    // Model Definition sits above every band, so the nodes it inherits come before any band's imports.
    if (const auto& file = inherited[std::size_t(InheritCategory::ModelDefinition)]) ImportDefinition(document, *file);

    for (auto& [prefab, file] : files) {
        ImportOutliner(document, *file, *prefab);
        InheritSources(document, prefab->uid, file);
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

    document.refreshEnabled();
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

PrefabResult MergePrefabs(Document& document, const std::filesystem::path& ownPath)
{
    PrefabResult result;
    const auto own = std::filesystem::absolute(ownPath).lexically_normal();
    Merge(document, own, {own}, result);
    return result;
}

} // namespace pulse::mdlasm
