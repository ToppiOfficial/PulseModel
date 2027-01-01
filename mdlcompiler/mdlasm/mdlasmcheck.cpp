// mdlasmcheck.cpp - see mdlasmcheck.h.

#include "mdlasm/mdlasmcheck.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "common/diagnostic.h"
#include "compile/compile.h"
#include "pulselimits.h"

namespace pulse::mdlasm {
namespace {

constexpr int kContentsSolid = 0x1;
constexpr int kContentsGrate = 0x8;

std::string Lowered(std::string text) {
    for (char& ch : text) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return text;
}

std::string Quoted(const std::string& name) { return "\"" + name + "\""; }

// How a warning names its node, the way the loader's passes do.
std::string Label(const std::string& kind, const std::string& name) {
    return name.empty() ? kind : kind + ": '" + name + "'";
}

void Warn(const std::string& label, const std::string& text) { pulse::diag::WarnAt({}, label + ": " + text); }

std::string Joined(const std::vector<std::string>& parts) {
    std::string result;
    for (const std::string& part : parts) result += (result.empty() ? "" : ", ") + part;
    return result;
}

// ---------------------------------------------------------------------------
// Model, materials, meshes and groups
// ---------------------------------------------------------------------------

void Definition(const Document& d) {
    if ((d.definition.contents & kContentsGrate) && (d.definition.contents & kContentsSolid))
        Warn("Model Definition", "the contents hold Grate and Solid; Grate is meant without Solid");

    constexpr const char* kLabels[] = {"Render Definition", "Bounding Box", "View Box", "Lighting Origin"};
    std::array<bool, std::size(kLabels)> seen{};
    for (const DefinitionNodeEntry& node : d.definitionNodes) {
        if (!node.enabled) continue;

        const auto kind = static_cast<std::size_t>(node.kind);
        if (std::exchange(seen[kind], true)) Warn(kLabels[kind], "only the first enabled one applies, this one is ignored");
    }
}

void Materials(const Document& d) {
    std::set<std::string> folders;
    for (const MaterialPath& node : d.materials.directories) {
        if (!node.enabled) continue;
        if (node.path.empty()) {
            Warn("Search Path", "the material folder is empty");
            continue;
        }

        std::string folder = Lowered(node.path);
        std::ranges::replace(folder, '\\', '/');
        if (folder.back() != '/') folder += '/';
        if (!folders.insert(std::move(folder)).second) Warn(Label("Search Path", node.path), "already listed, so this one adds nothing");
    }

    for (const MaterialReplace& node : d.materials.replaces)
        if (node.enabled && std::ranges::none_of(node.replacements, &MaterialRule::complete))
            Warn("Replace Material", "no material has a replacement, so the node changes nothing");
}

void Meshes(const Document& d) {
    for (const MeshEntry& mesh : d.meshes) {
        if (!mesh.enabled) continue;

        if (mesh.edit.name.empty()) Warn("Meshes", "a mesh has no name");
        if (std::ranges::count_if(mesh.edit.morphParams, &MeshMorphNode::enabled) > 1)
            Warn(Label("Meshes", mesh.edit.name), "several Mesh Morph nodes are enabled; only the first applies");
    }

    for (const ModelGroup& group : d.groups)
        if (group.enabled && std::ranges::none_of(group.choices, &ModelGroupChoice::enabled))
            Warn(Label("Model Group", group.name), "no choice is enabled");

    const auto changes = [](const MaterialRule& rule) { return rule.complete() && rule.to != rule.from; };
    for (const TextureGroup& group : d.textureGroups)
        if (group.enabled && std::ranges::none_of(group.replacements, changes))
            Warn(Label("Texture Group", group.name), "replaces no material, so its skin matches skin 0");
}

void Lods(const Document& d) {
    // The label the loader gives each LOD: its place in the list, the root being LOD 0.
    float highest = 0.0f;
    std::string highestLabel = "LOD 0";
    int index = 0, shadows = 0;
    for (const LodNode& node : d.lods) {
        if (!node.enabled) continue;

        const std::string label = node.shadow ? "Shadow LOD" : "LOD " + std::to_string(++index);
        if (node.shadow && ++shadows > 1) {
            Warn(Label("Shadow LOD", node.name), "only the first enabled one is used, this one is ignored");
            continue;
        }

        for (const LodComponent& component : node.removeComponents)
            if (component.name.empty()) Warn(Label(label, node.name), "an empty Remove Components entry is skipped");

        if (node.shadow || node.switchValue < 0.0f) continue;
        if (node.switchValue <= highest) {
            const char* relation = node.switchValue == highest ? "equals " : "is below ";
            Warn(Label(label, node.name), std::string("the switch value ") + relation + highestLabel + "'s; switch values must rise");
            continue;
        }
        highest = node.switchValue;
        highestLabel = label;
    }
}

// ---------------------------------------------------------------------------
// Skeleton
// ---------------------------------------------------------------------------

bool AlwaysCollapsed(const Document& d, const std::string& bone) {
    return std::ranges::any_of(d.boneFlags, [&](const BoneFlagNode& node) {
        return node.targetsBone() && node.kind == BoneFlag::AlwaysCollapse && Lowered(node.bone) == Lowered(bone);
    });
}

void BoneDefinitions(const Document& d) {
    for (const BoneDefinition& bone : d.bones)
        if (bone.enabled && bone.bone.empty()) Warn("Bone Definition", "no bone chosen, skipped");

    // The locked ones are inserted first, and the first of each bone counts.
    std::set<std::string> defined;
    for (const bool unlocked : {false, true}) {
        for (const BoneDefinition* bone : d.definitionOrder()) {
            if (!bone->targetsBone() || bone->bind.unlocked != unlocked) continue;

            const std::string label = Label("Bone Definition", bone->bone);
            if (AlwaysCollapsed(d, bone->bone)) Warn(label, "an Always Collapse node removes this bone");
            if (!defined.insert(Lowered(bone->bone)).second) Warn(label, "another definition already defines this bone, so this one is ignored");
        }
    }
}

void BoneNodes(const Document& d) {
    std::set<std::pair<std::string, BoneFlag>> flagged;
    for (const BoneFlagNode& node : d.boneFlags) {
        if (!node.enabled) continue;

        const std::string kind = node.kind == BoneFlag::BoneMerge ? "Bone Merge" : "Always Collapse";
        if (node.bone.empty()) Warn(kind, "no bone chosen, skipped");
        else if (!flagged.emplace(Lowered(node.bone), node.kind).second) Warn(Label(kind, node.bone), "another node already marks this bone");
    }

    std::map<std::string, Uid> lastContents;
    for (const BoneContentsNode& node : d.boneContents)
        if (node.targetsBone()) lastContents[Lowered(node.bone)] = node.uid;
    for (const BoneContentsNode& node : d.boneContents) {
        if (!node.enabled) continue;
        if (node.bone.empty()) {
            Warn("Bone Contents", "no bone chosen, skipped");
            continue;
        }

        const std::string label = Label("Bone Contents", node.bone);
        if ((node.contents & kContentsGrate) && (node.contents & kContentsSolid)) Warn(label, "Grate is meant without Solid");
        if (lastContents[Lowered(node.bone)] != node.uid) Warn(label, "a later node of the same bone replaces this one");
    }
}

// ---------------------------------------------------------------------------
// Bone markup
// ---------------------------------------------------------------------------

const char* MarkupKind(const BoneMarkupNode& node) {
    switch (node.kind()) {
    case BoneMarkupKind::Jiggle: return "Jigglebone";
    case BoneMarkupKind::Procedural: return "Procedural Bone";
    case BoneMarkupKind::Ik: return "IK Chain";
    }
    return "Procedural Bone";
}

const ProceduralSettings* DriverSettings(const BoneMarkupNode& node) {
    const auto* settings = std::get_if<ProceduralSettings>(&node.value);
    return settings && settings->mode == ProceduralMode::Driver ? settings : nullptr;
}

// The bones an entry drives: its own, then its additional ones.
std::vector<std::string> DrivenBones(const BoneMarkupNode& node) {
    std::vector<std::string> bones{Lowered(node.bone)};
    if (const auto* settings = DriverSettings(node))
        for (const ProceduralHelper& helper : settings->helpers)
            if (!helper.bone.empty()) bones.push_back(Lowered(helper.bone));
    return bones;
}

// Driver entries of one bone chain, and one jigglebone may sit below them. Any other entry sharing a bone, or one entry
// naming it twice, conflicts.
void MarkupClashes(const Document& d) {
    std::map<std::string, std::vector<const BoneMarkupNode*>> byBone;
    for (const BoneMarkupNode& node : d.boneMarkups)
        if (node.targetsBone())
            for (const std::string& bone : DrivenBones(node)) byBone[bone].push_back(&node);

    std::set<Uid> reported;
    for (const auto& [bone, nodes] : byBone) {
        const std::set<const BoneMarkupNode*> entries(nodes.begin(), nodes.end());
        const auto drivers = std::ranges::count_if(nodes, [](const BoneMarkupNode* node) { return DriverSettings(*node) != nullptr; });
        const auto jiggles = std::ranges::count(nodes, BoneMarkupKind::Jiggle, [](const BoneMarkupNode* node) { return node->kind(); });
        const auto others = static_cast<std::ptrdiff_t>(nodes.size()) - drivers - jiggles;
        if (nodes.size() < 2 || (others == 0 && jiggles <= 1 && entries.size() == nodes.size())) continue;

        for (const BoneMarkupNode* node : nodes) {
            if (!reported.insert(node->uid).second) continue;

            const auto other = std::ranges::find_if(nodes, [&](const BoneMarkupNode* entry) { return entry != node; });
            const std::string label = Label(MarkupKind(*node), node->bone);
            if (other == nodes.end()) Warn(label, "names bone " + Quoted(bone) + " more than once");
            else Warn(label, "bone " + Quoted(bone) + " is also used by " + Label(MarkupKind(**other), (*other)->bone));
        }
    }
}

// The triggers an entry compiles to on each of its bones. Smart Blend reads a Trigger Twist as one pose.
int CompiledTriggers(const ProceduralSettings& settings) {
    int count = 0;
    for (const ProceduralTrigger& trigger : settings.triggers)
        if (trigger.enabled) count += trigger.kind == TriggerKind::Twist && !settings.smartBlend ? 3 : 1;
    return count;
}

void DriverEntry(const std::string& label, const ProceduralSettings& settings, const std::map<std::string, int>& entries) {
    const auto chained = entries.find(Lowered(settings.driver));
    if (chained != entries.end() && chained->second > 1)
        Warn(label, "the driver " + Quoted(settings.driver) + " has several procedural entries; only its last one is read");
    if (settings.smartBlend && !(settings.twistRange >= 0.0f && settings.twistRange <= 180.0f))
        Warn(label, "the twist range must be 0 to 180 degrees");

    const int compiled = CompiledTriggers(settings);
    const std::string limit = std::to_string(limits::kMaxProceduralTriggers);
    if (compiled > limits::kMaxProceduralTriggers && settings.smartBlend)
        Warn(label, "Smart Blend reads only the first " + limit + " of its " + std::to_string(compiled) + " triggers");
    else if (compiled > limits::kMaxProceduralTriggers)
        Warn(label, "compiles to " + std::to_string(compiled) + " triggers (a Trigger Twist counts as 3); the engine holds " + limit +
                        " per bone and can crash above that");

    int number = 0;
    for (const ProceduralTrigger& trigger : settings.triggers) {
        ++number;
        if (settings.smartBlend || !trigger.enabled || trigger.kind != TriggerKind::Twist) continue;
        if (std::fmod(trigger.twistAngle, 180.0f) == 0.0f)
            Warn(label, "trigger " + std::to_string(number) + ": its twist angle makes duplicate triggers");
    }

    std::vector<std::string> unset;
    for (std::size_t i = 0; i < settings.helpers.size(); ++i)
        if (settings.helpers[i].bone.empty()) unset.push_back(std::to_string(i + 1));
    if (!unset.empty()) Warn(label, "additional bone " + Joined(unset) + " has no bone chosen, skipped");
}

void BoneMarkups(const Document& d) {
    MarkupClashes(d);

    // How many driver entries each bone has.
    std::map<std::string, int> entries;
    for (const BoneMarkupNode& node : d.boneMarkups) {
        const auto* settings = node.targetsBone() ? DriverSettings(node) : nullptr;
        if (!settings || settings->driver.empty()) continue;
        for (const std::string& bone : DrivenBones(node)) ++entries[bone];
    }

    for (const BoneMarkupNode& node : d.boneMarkups) {
        if (!node.enabled) continue;
        if (node.bone.empty()) {
            Warn(MarkupKind(node), "no bone chosen, skipped");
            continue;
        }
        if (const auto* settings = DriverSettings(node); settings && !settings->driver.empty())
            DriverEntry(Label(MarkupKind(node), node.bone), *settings, entries);
    }

    for (const JiggleChainOptimize& node : d.jiggleChainOptimizers) {
        const bool holds = std::ranges::any_of(node.members, [&](Uid member) {
            const auto markup = std::ranges::find(d.boneMarkups, member, &BoneMarkupNode::uid);
            if (markup != d.boneMarkups.end()) return markup->targetsBone() && markup->kind() == BoneMarkupKind::Jiggle;

            const auto chain = std::ranges::find(d.softChains, member, &SoftChainNode::uid);
            return chain != d.softChains.end() && chain->enabled && !chain->firstRoot().empty();
        });
        if (node.enabled && !holds) Warn("Jigglebone Chain Optimize", "holds no enabled jigglebone, so it does nothing");
    }
}

// ---------------------------------------------------------------------------
// Attachments, face and hitboxes
// ---------------------------------------------------------------------------

void Attachments(const Document& d) {
    for (const Attachment& attachment : d.attachments) {
        if (!attachment.enabled || attachment.declare) continue;

        if (attachment.name.empty())
            Warn("Attachment", attachment.bone.empty() ? "it has no name" : "the one on bone " + Quoted(attachment.bone) + " has no name");
        else if (attachment.bone.empty() && !attachment.absolute)
            Warn(Label("Attachment", attachment.name), "it has no bone and sits in model space");
    }

    for (const HitboxSet& set : d.hitboxSets)
        if (set.enabled && set.name.empty()) Warn("Hitbox Set", "it has no name");
}

// An eyeball keeps one upper and one lower lid, so a later one replaces it.
void Eyelids(const Document& d) {
    const auto compiled = [](const EyelidNode& lid) { return lid.enabled && !lid.name.empty() && lid.authored(); };
    for (auto lid = d.eyelids.begin(); lid != d.eyelids.end(); ++lid) {
        if (!compiled(*lid)) continue;

        const std::string label = Label("Eyelid", lid->name);
        if (lid->rightEye.empty() && lid->leftEye.empty()) Warn(label, "no eyeball is chosen, skipped");
        for (const std::string& eye : {lid->rightEye, lid->leftEye}) {
            const bool replaced = !eye.empty() && std::any_of(std::next(lid), d.eyelids.end(), [&](const EyelidNode& later) {
                return compiled(later) && later.type == lid->type &&
                       (Lowered(later.rightEye) == Lowered(eye) || Lowered(later.leftEye) == Lowered(eye));
            });
            const char* type = lid->type == EyelidType::Upper ? "upper" : "lower";
            if (replaced) Warn(label, std::string("a later ") + type + " eyelid of eyeball " + Quoted(eye) + " replaces this one");
        }
    }
}

void Face(const Document& d) {
    Eyelids(d);

    std::set<std::string> baked;
    for (const SetFlexNode& node : d.setFlexes) {
        if (!node.enabled) continue;
        if (node.morph.empty()) Warn("Set Flex", "no morph chosen, skipped");
        else if (!baked.insert(Lowered(node.morph)).second) Warn(Label("Set Flex", node.morph), "one above bakes this morph too, so both apply");
    }

    for (const CloneMorphNode& node : d.cloneMorphs) {
        if (!node.enabled) continue;
        if (node.name.empty()) Warn("Clone Morph", "no name, skipped");
        else if (node.morph.empty()) Warn(Label("Clone Morph", node.name), "no morph chosen, skipped");
    }

    const auto eyeballs = std::ranges::count_if(d.eyeballs, &Eyeball::enabled);
    const bool hasEyes = std::ranges::any_of(d.attachments, [](const Attachment& attachment) {
        return attachment.enabled && !attachment.declare && Lowered(attachment.name) == "eyes";
    });
    if (eyeballs && !hasEyes) Warn("Eyeballs", "they need an attachment named \"eyes\"; the model has none");
    if (eyeballs > limits::kMaxEyeballs)
        Warn("Eyeballs", "the model has " + std::to_string(eyeballs) + "; the game reads " + std::to_string(limits::kMaxEyeballs));
}

// ---------------------------------------------------------------------------
// Physics
// ---------------------------------------------------------------------------

void Pairs(const Document& d) {
    // Bone order does not matter.
    std::map<std::pair<std::string, std::string>, int> count;
    const auto key = [](const PhysicsPair& pair) {
        const std::string first = Lowered(pair.first), second = Lowered(pair.second);
        return first < second ? std::pair{first, second} : std::pair{second, first};
    };
    for (const PhysicsNode& node : d.physicsNodes)
        if (const auto* pair = std::get_if<PhysicsPair>(&node.value); pair && node.enabled) ++count[key(*pair)];

    for (const PhysicsNode& node : d.physicsNodes) {
        const auto* pair = std::get_if<PhysicsPair>(&node.value);
        if (!node.enabled || !pair) continue;

        const std::string label = Label("Physics", node.name.empty() ? pair->first + ", " + pair->second : node.name);
        const bool unset = pair->first.empty() || pair->second.empty();
        if (unset) Warn(Label("Physics", node.name), "a collision pair needs two bones, skipped");
        else if (Lowered(pair->first) == Lowered(pair->second)) Warn(label, "a pair needs two different bones");
        else if (count[key(*pair)] > 1) Warn(label, "another pair names the same two bones; their order does not matter");
    }
}

void Physics(const Document& d) {
    for (const PhysicsNode& node : d.physicsNodes) {
        if (!node.enabled) continue;

        if (const auto* joint = std::get_if<PhysicsJoint>(&node.value)) {
            const std::string label = Label("Physics", node.name.empty() ? joint->bone : node.name);
            const bool unset = std::ranges::all_of(joint->axes, [](const PhysicsAxis& axis) { return axis.mode == PhysicsAxisMode::Unset; });
            if (joint->bone.empty()) Warn(label, "the joint has no bone, skipped");
            else if (unset) Warn(label, "the joint sets no axis, so it changes nothing");
        } else if (const auto* body = std::get_if<PhysicsBody>(&node.value)) {
            const std::string label = Label("Physics", node.name.empty() ? body->bone : node.name);
            if (body->bone.empty()) Warn(label, "the body override has no bone, skipped");
            else if (body->mode == PhysicsBodyMode::Merge && body->mergeInto.empty()) Warn(label, "it merges into no bone, so it stays a body of its own");
        }
    }
    Pairs(d);
}

// ---------------------------------------------------------------------------
// Prefabs
// ---------------------------------------------------------------------------

void JointsPrefab(const PrefabNode& node) {
    const std::string label = Label("Prefab", node.name);
    if (!node.jigglebones && !node.proceduralbones && !node.hitboxes && !node.attachments) Warn(label, "imports nothing");

    std::set<std::string> from;
    for (const HitboxSetRename& rename : node.hitboxSetRenames) {
        if (!rename.enabled) continue;
        if (!rename.complete()) {
            Warn(label, "a hitbox set rename has no From or no To name, skipped");
            continue;
        }
        if (!from.insert(Lowered(rename.from)).second) Warn(label, Quoted(rename.from) + " is renamed twice; only the first applies");
        if (!node.hitboxes) Warn(label, "the rename of " + Quoted(rename.from) + " does nothing while hitboxes are not imported");
    }
}

void Prefabs(const Document& d) {
    for (const PrefabNode& node : d.prefabs) {
        if (!node.enabled) continue;
        if (node.kind == PrefabKind::Assembly) {
            if (node.path.empty()) Warn(Label("Prefab", node.name), "it has no prefab file, skipped");
            continue;
        }

        if (!node.source || !d.findSource(node.source)) Warn(Label("Prefab", node.name), "it has no source file, skipped");
        else if (node.kind == PrefabKind::Joints) JointsPrefab(node);
    }

    // The names of InheritCategory, in order.
    constexpr const char* kCategories[] = {"Model Definition", "Skeleton", "Level Of Details", "Physics Definition", "Meshes",
                                           "Model Group", "Texture Group", "Material Markup", "Bone Markup List", "Procedural Bones",
                                           "Jigglebones", "IK Data", "Attachments List", "Face Markup", "Hitbox List", "Physics Shape",
                                           "Game Data"};
    static_assert(std::size(kCategories) == kInheritCategoryCount);
    for (std::size_t i = 0; i < kInheritCategoryCount; ++i) {
        const Uid prefab = d.inherits[i].prefab;
        if (!prefab) continue;

        const auto node = std::ranges::find(d.prefabs, prefab, &PrefabNode::uid);
        if (node == d.prefabs.end() || node->kind != PrefabKind::Assembly)
            Warn(kCategories[i], "the prefab it inherits from is not in the file, so nothing is inherited");
        else if (!node->enabled)
            Warn(kCategories[i], "the prefab '" + node->name + "' it inherits from is disabled, so nothing is inherited");
    }
}

// ---------------------------------------------------------------------------
// Game Data
// ---------------------------------------------------------------------------

void GameData(const Document& d) {
    std::vector<const FirstPersonLegsNode*> written;
    for (const FirstPersonLegsNode& node : d.firstPersonLegs) {
        if (!node.enabled || node.model.empty()) continue;

        const std::string label = Label("First Person Legs", node.model);
        if (std::ranges::any_of(written, [&](const auto* other) { return compile::SameModelName(other->model, node.model); })) {
            Warn(label, "one above writes the same model, so this one is skipped");
            continue;
        }
        written.push_back(&node);
        if (node.chest.empty()) Warn(label, "no chest bone chosen, so the head and arms stay");
        if (node.chest.empty() && !node.spine.empty()) Warn(label, "a spine bone needs a chest bone, so the torso moves with the animations");
        if (node.ownScale && node.scale < 0.0f) Warn(label, "its own scale is below 0, so the model is mirrored");
    }
}

// ---------------------------------------------------------------------------
// Animation Graph
// ---------------------------------------------------------------------------

const char* SocketTitle(AnimSocket kind) {
    switch (kind) {
    case AnimSocket::Clip: return "a clip";
    case AnimSocket::ClipSet: return "a blend";
    case AnimSocket::Animation: return "an animation";
    case AnimSocket::Weights: return "a weight list";
    case AnimSocket::Sequence: return "a sequence";
    case AnimSocket::Pose: return "a pose parameter";
    case AnimSocket::Modifier: return "an activity modifier";
    case AnimSocket::IkLock: return "an IK lock";
    case AnimSocket::IkRule: return "an IK rule";
    case AnimSocket::Model: return "an included model";
    case AnimSocket::Declare: return "a declared sequence";
    case AnimSocket::DeclareAnim: return "a declared animation";
    case AnimSocket::KeyValues: return "key values";
    case AnimSocket::Transition: return "a transition";
    case AnimSocket::Any: break;
    }
    return "anything";
}

const char* NodeKind(AnimNodeType type) {
    switch (type) {
    case AnimNodeType::Out: return "Animation Out";
    case AnimNodeType::Clip: return "Anim Clip";
    case AnimNodeType::Animation: return "Animation";
    case AnimNodeType::Sequence: return "Sequence";
    case AnimNodeType::WeightList: return "Weight List";
    case AnimNodeType::Command: return "Command";
    case AnimNodeType::Blend: return "Blend";
    case AnimNodeType::Walk: return "Walk Anim";
    case AnimNodeType::Layer: return "Layer";
    case AnimNodeType::PoseParam: return "Pose Param";
    case AnimNodeType::ActivityModifier: return "Activity Modifier";
    case AnimNodeType::IkLock: return "IK Lock";
    case AnimNodeType::IkRule: return "IK Rule";
    case AnimNodeType::IncludeModel: return "Include Model";
    case AnimNodeType::DeclareSequence: return "Declare Sequence";
    case AnimNodeType::DeclareAnimation: return "Declare Animation";
    case AnimNodeType::KeyValues: return "Key Values";
    case AnimNodeType::Subgraph: return "Subgraph";
    case AnimNodeType::Transition: return "Transition";
    default: return "Animation Graph";
    }
}

// A node inside a Subgraph is named with it.
std::string NodeLabel(const Document& d, const AnimNode& node) {
    const AnimNode* owner = node.graph ? d.findAnimNode(node.graph) : nullptr;
    const std::string own = Label(NodeKind(node.type), node.name);
    return owner ? owner->name + " > " + own : own;
}

// The nodes Animation Out reaches, through the layers of the sequences as well.
std::set<Uid> Reached(const Document& d, const AnimScript& script) {
    std::set<Uid> reached;
    const auto add = [&](Uid node) {
        if (!reached.insert(node).second) return;
        for (const Uid uid : animUpstream(d, node)) reached.insert(uid);
    };
    for (const AnimScriptAnim& anim : script.anims) add(anim.node);
    for (const AnimScriptSequence& sequence : script.sequences) {
        add(sequence.node);
        for (const Uid member : sequence.members) add(member);
    }
    for (const AnimScriptInclude& include : script.includeModels) add(include.node);
    return reached;
}

// Whether the clip is stored as the difference from a reference, which only plays right in a delta sequence.
bool IsDifference(const Document& d, const AnimNode& cell) {
    std::set<Uid> seen;
    const AnimNode* node = cell.type == AnimNodeType::Animation ? animInput(d, cell, 0) : &cell;
    for (; node && node->type == AnimNodeType::Command && seen.insert(node->uid).second; node = animInput(d, *node, 0))
        if (node->command.kind == AnimCommand::Subtract || node->command.kind == AnimCommand::LinearDelta) return true;
    return false;
}

void CompilerName(const std::string& label, const std::string& name) {
    if (!name.empty() && name.front() == '@') Warn(label, "a name starting with @ is one the compiler gives its own animations");
}

void SequenceNode(const Document& d, const AnimNode& node, const std::string& label) {
    const AnimSequenceData& data = node.sequence;
    CompilerName(label, node.name);
    if (data.activity.empty() && data.activityWeight != 0) Warn(label, "the activity weight has no activity, so it is not written");
    for (const auto& event : data.events) {
        if (event.name.empty()) Warn(label, "the event at frame " + std::to_string(event.frame) + " has no name");
        if (event.frame < 0) Warn(label, "event " + Quoted(event.name) + " has a negative frame");
        if (event.options.size() > 64) Warn(label, "the options of event " + Quoted(event.name) + " are cut after 64 characters");
    }
    if (data.delta != AnimDeltaMode::None && (data.worldSpace || data.worldRelative)) Warn(label, "delta and world space are both set");

    if (!animUsesClipSettings(d, node)) {
        if (animInput(d, node, 1)) Warn(label, "its weight list has no effect, because the linked Animation uses its own");
        if (!animEntries(d, node, AnimNodeType::IkRule).empty())
            Warn(label, "its IK rules have no effect, because the linked Animation uses its own");
    }

    const auto cells = animSequenceCells(d, node);
    const bool difference = std::ranges::any_of(cells, [&](const AnimNode* cell) { return IsDifference(d, *cell); });
    if (difference && data.delta == AnimDeltaMode::None)
        Warn(label, "a Subtract or Linear Delta leaves only the difference from its reference, but the sequence is not a delta, so it "
                    "plays as a full pose");
}

// The game parses the block as KeyValues: quotes close and braces pair, `//` runs to the line end.
void KeyValuesNode(const AnimNode& node, const std::string& label) {
    if (node.text.find_first_not_of(" \t\r\n") == std::string::npos) {
        Warn(label, "the block is empty");
        return;
    }

    int depth = 0;
    bool quoted = false, unbalanced = false;
    for (std::size_t i = 0; i < node.text.size(); ++i) {
        const char c = node.text[i];
        if (quoted) {
            quoted = c != '"';
        } else if (c == '"') {
            quoted = true;
        } else if (c == '/' && i + 1 < node.text.size() && node.text[i + 1] == '/') {
            i = std::min(node.text.find('\n', i), node.text.size());
        } else if (c == '{') {
            ++depth;
        } else if (c == '}' && --depth < 0) {
            unbalanced = true;
        }
    }
    if (quoted) Warn(label, "a quoted string is not closed");
    if (unbalanced || depth != 0) Warn(label, "the braces do not pair up");
}

void SubgraphNode(const Document& d, const AnimNode& node, const std::string& label) {
    // A socket whose kind was changed keeps its links.
    const auto checkKind = [&](const std::vector<AnimGraphSocket>& sockets, const AnimLink& link) {
        if (link.toSocket < 0 || link.toSocket >= static_cast<int>(sockets.size())) return;

        const AnimGraphSocket& socket = sockets[static_cast<std::size_t>(link.toSocket)];
        const AnimSocket kind = animLinkKind(d, link);
        if (socket.kind == AnimSocket::Any || kind == AnimSocket::Any || socket.kind == kind) return;

        Warn(label, "socket " + Quoted(socket.name) + " takes " + SocketTitle(socket.kind) + ", but " + SocketTitle(kind) + " is linked to it");
    };

    std::map<int, int> fed;
    for (const AnimLink& link : d.animLinks) {
        if (link.to == node.uid) checkKind(node.graphInputs, link);

        const AnimNode* target = d.findAnimNode(link.to);
        if (!target || target->graph != node.uid || target->type != AnimNodeType::GraphOutput || target->muted) continue;
        checkKind(node.graphOutputs, link);
        ++fed[link.toSocket];
    }
    for (const auto& [socket, count] : fed)
        if (count > 1 && socket >= 0 && socket < static_cast<int>(node.graphOutputs.size()))
            Warn(label, "the output " + Quoted(node.graphOutputs[static_cast<std::size_t>(socket)].name) +
                            " is fed by more than one Graph Output; only the first is read");
}

void OutNode(const Document& d, const AnimScript& script, const AnimNode& node, bool first) {
    const bool linked = std::ranges::any_of(d.animLinks, [&](const AnimLink& link) { return link.to == node.uid; });
    if (script.sequences.empty() && script.includeModels.empty()) {
        if (first) Warn(NodeLabel(d, node), "no sequence is listed, so only the reference sequence is written");
    } else if (!linked) {
        Warn(NodeLabel(d, node), "nothing is linked to it");
    }
}

void GraphNode(const Document& d, const AnimScript& script, const AnimNode& node, const std::string& label) {
    switch (node.type) {
    case AnimNodeType::Clip:
        if (!node.clip.bindPose && !node.clip.source) Warn(label, "it has no animation file, so it holds the bind pose");
        if (node.clip.startFrame < 0) Warn(label, "the start frame is negative");
        break;
    case AnimNodeType::Animation: CompilerName(label, node.name); break;
    case AnimNodeType::Sequence: SequenceNode(d, node, label); break;
    case AnimNodeType::ActivityModifier:
        if (node.name.empty()) Warn(label, "the modifier is empty");
        break;
    case AnimNodeType::Transition:
        if (node.name.empty()) Warn(label, "the name is empty");
        break;
    case AnimNodeType::IncludeModel: {
        const std::string path = Lowered(node.name);
        if (path.starts_with("models/") || path.starts_with("models\\"))
            Warn(label, "the path is already below models/, so it is written as models/" + node.name);
        break;
    }
    case AnimNodeType::DeclareAnimation:
        if (node.name.empty()) Warn(label, "it names no animation");
        CompilerName(label, node.name);
        [[fallthrough]];
    case AnimNodeType::DeclareSequence:
        if (script.includeModels.empty()) Warn(label, "no model is included, so nothing fills the slot");
        break;
    case AnimNodeType::KeyValues: KeyValuesNode(node, label); break;
    case AnimNodeType::PoseParam:
        if (node.name.empty()) Warn(label, "it names no pose parameter");
        else if (std::ranges::none_of(d.poseParameters, [&](const AnimPoseParameter& param) { return Lowered(param.name) == Lowered(node.name); }))
            Warn(label, "the pose parameter is not declared");
        break;
    case AnimNodeType::WeightList:
        for (const AnimWeightEntry& entry : node.weights.entries)
            if (entry.posSet && entry.posWeight > 0.0f && entry.weight == 0.0f)
                Warn(label, "bone " + Quoted(entry.bone) + " has a position weight but no weight");
        break;
    case AnimNodeType::Command:
        if ((node.command.kind == AnimCommand::Motion || node.command.kind == AnimCommand::RefMotion) && node.command.motiontype == 0)
            Warn(label, "no motion control is chosen, so it extracts nothing");
        if (node.command.kind == AnimCommand::IkFixup && node.command.ikfixup.autosteps) Warn(label, "an IK fixup does not support autosteps");
        break;
    default: break;
    }
}

void PoseParameters(const Document& d) {
    std::set<std::string> names;
    for (const AnimPoseParameter& param : d.poseParameters) {
        const std::string label = Label("Pose Parameter", param.name);
        if (param.name.empty()) Warn(label, "the name is empty, skipped");
        else if (!names.insert(Lowered(param.name)).second) Warn(label, "another pose parameter has this name, skipped");

        if (param.min == param.max) Warn(label, "the range is empty");
        if (param.max < param.min) Warn(label, "the maximum is below the minimum");
    }
}

} // namespace

void WarnInputs(const Document& document) {
    Definition(document);
    Materials(document);
    Meshes(document);
    Lods(document);
    BoneDefinitions(document);
    BoneNodes(document);
    BoneMarkups(document);
    Attachments(document);
    Face(document);
    Physics(document);
    Prefabs(document);
    GameData(document);
}

void WarnAnimationInputs(const Document& document, const AnimScript& script) {
    PoseParameters(document);

    const auto authored = [](const AnimNode& node) { return node.type != AnimNodeType::Out && node.type != AnimNodeType::Frame; };
    if (std::ranges::none_of(document.animNodes, authored)) return;

    const std::set<Uid> reached = Reached(document, script);
    bool firstOut = true;
    for (const AnimNode& node : document.animNodes) {
        if (node.type == AnimNodeType::Out) {
            OutNode(document, script, node, !node.graph && std::exchange(firstOut, false));
            continue;
        }
        if (node.type == AnimNodeType::Frame || node.type == AnimNodeType::GraphInput || node.type == AnimNodeType::GraphOutput) continue;
        if (node.muted || animGraphMuted(document, node.graph)) continue;

        const std::string label = NodeLabel(document, node);
        if (node.type == AnimNodeType::Subgraph) {
            SubgraphNode(document, node, label);
            continue;
        }
        if (!reached.contains(node.uid)) {
            Warn(label, "not connected to Animation Out, so it is not compiled");
            continue;
        }
        GraphNode(document, script, node, label);
    }
}

} // namespace pulse::mdlasm
