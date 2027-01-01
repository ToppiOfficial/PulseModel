// mdlasmdoc.cpp - looking up a Document's nodes, and the order its Outliner gives them. See mdlasmdoc.h.

#include "mdlasm/mdlasmdoc.h"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace pulse::mdlasm {

const SourceFile* Document::findSource(Uid uid) const
{
    const auto found = std::ranges::find(sources, uid, &SourceFile::uid);
    if (found != sources.end()) return &*found;

    const auto inherited = inheritedSources.find(uid);
    return inherited == inheritedSources.end() ? nullptr : inherited->second;
}

const MeshEntry* Document::findMesh(Uid uid) const
{
    const auto found = std::ranges::find(meshes, uid, &MeshEntry::uid);
    return found == meshes.end() ? nullptr : &*found;
}

const MeshEditNode* Document::findMeshEdit(Uid uid) const
{
    const auto found = std::ranges::find(meshEdits, uid, &MeshEditNode::uid);
    return found == meshEdits.end() ? nullptr : &*found;
}

const Folder* Document::findFolder(Uid uid) const
{
    const auto found = std::ranges::find(folders, uid, &Folder::uid);
    return found == folders.end() ? nullptr : &*found;
}

const AnimNode* Document::findAnimNode(Uid uid) const
{
    const auto found = std::ranges::find(animNodes, uid, &AnimNode::uid);
    return found == animNodes.end() ? nullptr : &*found;
}

const FlexNode* Document::findFlexNode(Uid uid) const
{
    const auto found = std::ranges::find(flexNodes, uid, &FlexNode::uid);
    return found == flexNodes.end() ? nullptr : &*found;
}

HitboxSet* Document::findHitboxSet(Uid uid)
{
    const auto found = std::ranges::find(hitboxSets, uid, &HitboxSet::uid);
    return found == hitboxSets.end() ? nullptr : &*found;
}

std::vector<std::string> SoftChainNode::roots() const
{
    std::vector<std::string> bones{root};
    if (multiple) bones.insert(bones.end(), moreRoots.begin(), moreRoots.end());
    std::erase(bones, std::string());
    return bones;
}

std::string SoftChainNode::firstRoot() const
{
    const auto bones = roots();
    return bones.empty() ? std::string() : bones.front();
}

bool Document::folderActive(Uid uid) const
{
    const auto* found = findFolder(uid);
    if (!found) return true;
    if (!found->enabled) return false;

    // The folder the row sits in, if any.
    std::optional<Uid> parent;
    VisitOutline(*this, [&](const OutlineItem& item, Band, const OutlineItem* holder) {
        if (item.row == RowRef{RowType::Folder, uid} && holder && holder->row.type == RowType::Folder) parent = holder->row.uid;
    });
    return !parent || folderActive(*parent);
}

Band ScopeBand(PrefabScope scope)
{
    switch (scope) {
    case PrefabScope::All: return Band::Prefabs;
    case PrefabScope::Meshes: return Band::Meshes;
    case PrefabScope::ModelGroups: return Band::ModelGroups;
    case PrefabScope::MaterialMarkup: return Band::MaterialMarkup;
    case PrefabScope::Lods: return Band::Lods;
    case PrefabScope::Skeleton: return Band::Skeleton;
    case PrefabScope::ProceduralBones: return Band::ProceduralBones;
    case PrefabScope::Attachments: return Band::Attachments;
    case PrefabScope::Eyeballs: return Band::FaceMarkup;
    case PrefabScope::Hitboxes: return Band::Hitboxes;
    case PrefabScope::Physics: return Band::Physics;
    case PrefabScope::TextureGroups: return Band::TextureGroups;
    case PrefabScope::Jigglebones: return Band::Jigglebones;
    case PrefabScope::IkData: return Band::IkData;
    case PrefabScope::BoneMarkup: return Band::BoneMarkup;
    case PrefabScope::PhysicsShapes: return Band::PhysicsShapes;
    case PrefabScope::GameData: return Band::GameData;
    }
    return Band::Prefabs;
}

std::optional<PrefabScope> BandScope(Band band)
{
    for (auto scope = std::uint32_t(0); scope <= kPrefabScopeLast; ++scope)
        if (ScopeBand(PrefabScope(scope)) == band) return PrefabScope(scope);
    return std::nullopt;
}

std::vector<RowRef> BandRows(const Document& document, Band band)
{
    std::vector<RowRef> rows;
    const auto walk = [&](const auto& self, const std::vector<OutlineItem>& items) -> void {
        for (const auto& item : items) {
            rows.push_back(item.row);
            self(self, item.children);
        }
    };
    walk(walk, document.outline[std::size_t(band)]);
    return rows;
}

namespace {

RowType DefinitionRow(DefinitionNode kind)
{
    switch (kind) {
    case DefinitionNode::Render: return RowType::Render;
    case DefinitionNode::BoundingBox: return RowType::BoundingBox;
    case DefinitionNode::ViewBox: return RowType::ViewBox;
    case DefinitionNode::LightingOrigin: return RowType::LightingOrigin;
    }
    return RowType::Render;
}

// Orders a node list as the tree lists its rows; a node without a row keeps its place after them.
template<class List, class RowOf>
void Reorder(List& list, const std::map<RowRef, std::size_t>& order, RowOf rowOf)
{
    const auto key = [&](const auto& node) {
        const auto found = order.find(rowOf(node));
        return found == order.end() ? SIZE_MAX : found->second;
    };
    if (std::ranges::is_sorted(list, {}, key)) return;

    std::ranges::stable_sort(list, {}, key);
}

template<class List>
void Reorder(List& list, const std::map<RowRef, std::size_t>& order, RowType type)
{
    Reorder(list, order, [type](const auto& node) { return RowRef{type, node.uid}; });
}

} // namespace

void ApplyOutline(Document& document)
{
    struct Place
    {
        Band band = Band::Meshes;
        std::optional<RowRef> owner; // the nearest row above that is no folder
        bool active = true; // every folder around the row is on
        Uid optimizer = 0;  // the Jigglebone Chain Optimize the row sits in
    };
    std::map<RowRef, std::size_t> order;
    std::map<RowRef, Place> places;
    const auto walk = [&](const auto& self, const std::vector<OutlineItem>& items, Band band,
                          const std::optional<RowRef>& owner, bool active, Uid optimizer) -> void {
        for (const auto& item : items) {
            order.emplace(item.row, order.size());
            places.emplace(item.row, Place{band, owner, active, optimizer});

            bool inside = active;
            const bool isFolder = item.row.type == RowType::Folder;
            if (isFolder) {
                const auto* folder = document.findFolder(item.row.uid);
                inside = active && (!folder || folder->enabled);
            }
            const Uid holder = item.row.type == RowType::JiggleChainOptimize ? item.row.uid : optimizer;
            self(self, item.children, band, isFolder ? owner : std::optional(item.row), inside, holder);
        }
    };
    for (std::size_t band = 0; band < kBandCount; ++band)
        walk(walk, document.outline[band], Band(band), std::nullopt, true, Uid{});

    Reorder(document.definitionNodes, order, [](const DefinitionNodeEntry& node) {
        return RowRef{DefinitionRow(node.kind), node.uid};
    });
    Reorder(document.meshes, order, RowType::Mesh);
    Reorder(document.meshEdits, order, RowType::MeshBandEdit);
    Reorder(document.groups, order, RowType::ModelGroup);
    Reorder(document.textureGroups, order, RowType::TextureGroup);
    Reorder(document.materials.directories, order, RowType::MaterialPath);
    Reorder(document.materials.replaces, order, RowType::MaterialReplace);
    Reorder(document.bones, order, RowType::BoneDefinition);
    Reorder(document.setBindPoses, order, RowType::SetBindPose);
    Reorder(document.boneContents, order, RowType::BoneContents);
    Reorder(document.boneFlags, order, RowType::BoneFlag);
    Reorder(document.attachments, order, RowType::Attachment);
    Reorder(document.eyeballs, order, RowType::Eyeball);
    Reorder(document.eyelids, order, RowType::Eyelid);
    Reorder(document.setFlexes, order, RowType::SetFlex);
    Reorder(document.cloneMorphs, order, RowType::CloneMorph);
    Reorder(document.hitboxSets, order, RowType::HitboxSet);
    Reorder(document.physicsNodes, order, RowType::Physics);
    Reorder(document.boneMarkups, order, RowType::BoneMarkup);
    Reorder(document.jiggleChainOptimizers, order, RowType::JiggleChainOptimize);
    Reorder(document.softChains, order, RowType::SoftChain);
    Reorder(document.prefabs, order, RowType::Prefab);
    Reorder(document.lods, order, RowType::Lod);
    Reorder(document.firstPersonLegs, order, RowType::FirstPersonLegs);
    Reorder(document.folders, order, RowType::Folder);

    const auto placeOf = [&](RowType type, Uid uid) -> const Place* {
        const auto found = places.find({type, uid});
        return found == places.end() ? nullptr : &found->second;
    };
    const auto follow = [&](auto& nodes, RowType type) {
        for (auto& node : nodes) {
            const auto* place = placeOf(type, node.uid);
            node.enabled = node.userEnabled && (!place || place->active);
        }
    };
    for (auto& node : document.definitionNodes) {
        const auto* place = placeOf(DefinitionRow(node.kind), node.uid);
        node.enabled = node.userEnabled && (!place || place->active);
    }
    follow(document.meshes, RowType::Mesh);
    follow(document.meshEdits, RowType::MeshBandEdit);
    follow(document.groups, RowType::ModelGroup);
    follow(document.textureGroups, RowType::TextureGroup);
    follow(document.materials.directories, RowType::MaterialPath);
    follow(document.materials.replaces, RowType::MaterialReplace);
    follow(document.lods, RowType::Lod);
    follow(document.firstPersonLegs, RowType::FirstPersonLegs);
    follow(document.bones, RowType::BoneDefinition);
    follow(document.setBindPoses, RowType::SetBindPose);
    follow(document.boneContents, RowType::BoneContents);
    follow(document.boneFlags, RowType::BoneFlag);
    follow(document.attachments, RowType::Attachment);
    follow(document.eyeballs, RowType::Eyeball);
    follow(document.eyelids, RowType::Eyelid);
    follow(document.setFlexes, RowType::SetFlex);
    follow(document.cloneMorphs, RowType::CloneMorph);
    follow(document.hitboxSets, RowType::HitboxSet);
    follow(document.physicsNodes, RowType::Physics);
    follow(document.boneMarkups, RowType::BoneMarkup);
    follow(document.jiggleChainOptimizers, RowType::JiggleChainOptimize);
    follow(document.softChains, RowType::SoftChain);
    follow(document.prefabs, RowType::Prefab);

    for (auto& optimizer : document.jiggleChainOptimizers) optimizer.members.clear();
    for (const auto& markup : document.boneMarkups) {
        const auto* place = placeOf(RowType::BoneMarkup, markup.uid);
        if (!place || !place->optimizer) continue;

        const auto optimizer = std::ranges::find(document.jiggleChainOptimizers, place->optimizer, &JiggleChainOptimize::uid);
        if (optimizer != document.jiggleChainOptimizers.end()) optimizer->members.push_back(markup.uid);
    }
    for (const auto& chain : document.softChains) {
        const auto* place = placeOf(RowType::SoftChain, chain.uid);
        if (!place || !place->optimizer) continue;

        const auto optimizer = std::ranges::find(document.jiggleChainOptimizers, place->optimizer, &JiggleChainOptimize::uid);
        if (optimizer != document.jiggleChainOptimizers.end()) optimizer->members.push_back(chain.uid);
    }

    for (auto& bone : document.bones) {
        const auto* place = placeOf(RowType::BoneDefinition, bone.uid);
        const bool nested = place && place->owner && place->owner->type == RowType::BoneDefinition;
        bone.owner = nested ? place->owner->uid : 0;
    }
    for (auto& node : document.meshEdits) {
        const auto* place = placeOf(RowType::MeshBandEdit, node.uid);
        if (!place) continue;

        node.band = place->band == Band::BoneMarkup ? EditBand::BoneMarkup
            : place->band == Band::Skeleton ? EditBand::Skeleton
                                            : EditBand::Meshes;
    }
    for (auto& node : document.prefabs) {
        if (node.kind != PrefabKind::Assembly) continue;

        if (const auto* place = placeOf(RowType::Prefab, node.uid))
            node.scope = BandScope(place->band).value_or(PrefabScope::All);
    }
}

const BoneDefinition* Document::findBoneDefinition(Uid uid) const
{
    const auto found = std::ranges::find(bones, uid, &BoneDefinition::uid);
    return found == bones.end() ? nullptr : &*found;
}

const BoneDefinition& Document::rootDefinition(const BoneDefinition& bone) const
{
    const auto* root = &bone;
    for (auto depth = bones.size(); root->owner && depth; --depth) {
        const auto* owner = findBoneDefinition(root->owner);
        if (!owner) break;

        root = owner;
    }
    return *root;
}

const std::string& Document::definedParent(const BoneDefinition& bone) const
{
    auto uid = bone.owner;
    for (auto depth = bones.size(); uid && depth; --depth) {
        const auto* owner = findBoneDefinition(uid);
        if (!owner) break;
        if (owner->targetsBone()) return owner->bone;

        uid = owner->owner;
    }
    return bone.bind.parent;
}

std::vector<const BoneDefinition*> Document::definitionOrder() const
{
    std::map<Uid, std::vector<const BoneDefinition*>> nested;
    std::vector<const BoneDefinition*> pending;
    for (const auto& bone : bones) {
        if (bone.owner && findBoneDefinition(bone.owner)) nested[bone.owner].push_back(&bone);
        else pending.push_back(&bone);
    }
    std::ranges::reverse(pending);

    std::vector<const BoneDefinition*> order;
    order.reserve(bones.size());
    while (!pending.empty()) {
        const auto* bone = pending.back();
        pending.pop_back();
        order.push_back(bone);

        const auto children = nested.find(bone->uid);
        if (children != nested.end())
            pending.insert(pending.end(), children->second.rbegin(), children->second.rend());
    }
    return order;
}

} // namespace pulse::mdlasm
