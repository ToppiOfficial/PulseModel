// mdlasmread.cpp - decodes an .mdlasm into a Document. See mdlasmdoc.h.
//
// Record layouts follow the Model Assembler's writer. A record only ever gains fields at its end:
// a reader takes the fields it knows, so optional tails are read when bytes remain.

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>

#include "mdlasm/mdlasmdoc.h"
#include "mdlasm/mdlasmfile.h"

namespace pulse::mdlasm {

namespace limits = pulse::limits;

namespace {

Uid g_nextUid = (Uid(1) << 63);

Uid newUid() { return ++g_nextUid; }


constexpr std::uint32_t tag(char a, char b, char c, char d)
{
    return std::uint32_t(std::uint8_t(a)) | std::uint32_t(std::uint8_t(b)) << 8 |
           std::uint32_t(std::uint8_t(c)) << 16 | std::uint32_t(std::uint8_t(d)) << 24;
}

constexpr std::uint32_t SummaryChunk = tag('S', 'U', 'M', 'M');
constexpr std::uint32_t DefinitionChunk = tag('M', 'D', 'E', 'F');
constexpr std::uint32_t SourcesChunk = tag('S', 'R', 'C', 'S');
constexpr std::uint32_t BlobChunk = tag('B', 'L', 'O', 'B');
// The Outliner tree: one record per band, holding its rows nested as the Outliner shows them.
constexpr std::uint32_t OutlineChunk = tag('T', 'R', 'E', 'E');
constexpr std::uint32_t PhysicsSettingsChunk = tag('P', 'H', 'Y', 'S');
constexpr std::uint32_t LodSettingsChunk = tag('L', 'O', 'D', 'C');
constexpr std::uint32_t FlexNodesChunk = tag('F', 'L', 'X', 'N');
constexpr std::uint32_t FlexLinksChunk = tag('F', 'L', 'X', 'L');
constexpr std::uint32_t FlexWrinklesChunk = tag('F', 'L', 'X', 'W');
constexpr std::uint32_t FlexVarsChunk = tag('F', 'L', 'X', 'V');
constexpr std::uint32_t FlexSplitsChunk = tag('F', 'L', 'X', 'S');
// The root graph's nodes, each Subgraph holding its own nodes and links, and the root graph's links.
constexpr std::uint32_t AnimNodesChunk = tag('A', 'N', 'O', 'D');
constexpr std::uint32_t AnimLinksChunk = tag('A', 'L', 'N', 'K');
constexpr std::uint32_t PoseParamsChunk = tag('P', 'P', 'R', 'M');
// Category inheritance as (category, prefab node, overridden keys) records.
constexpr std::uint32_t InheritsChunk = tag('I', 'N', 'H', 'R');
constexpr std::uint32_t ImportedSwitchesChunk = tag('I', 'M', 'S', 'W');
// Editor-only graph canvas views; nothing in it compiles.
constexpr std::uint32_t GraphViewsChunk = tag('G', 'V', 'E', 'W');
// Editor-only node comments; nothing in it compiles.
constexpr std::uint32_t NotesChunk = tag('N', 'O', 'T', 'E');
// Editor-only compile output folder; Studio moves the compiled files, nothing in it compiles.
constexpr std::uint32_t CompileTargetChunk = tag('O', 'U', 'T', 'P');
// Editor-only Studio scripts; nothing in it compiles.
constexpr std::uint32_t ScriptsChunk = tag('S', 'C', 'R', 'P');

// Enumerations stored as u32 are range checked so a bad value fails its record, not the file.
template<class E>
E readEnum(core::BinaryReader& in, std::uint32_t last)
{
    const auto value = in.read<std::uint32_t>();
    if (value > last) throw std::runtime_error("Invalid model value.");
    return E(value);
}

math::Vector3 readVector(core::BinaryReader& in)
{
    math::Vector3 v;
    v.x = in.read<float>();
    v.y = in.read<float>();
    v.z = in.read<float>();
    return v;
}

RenderDefinition readRenderSettings(core::BinaryReader& in)
{
    RenderDefinition render;
    render.pass = readEnum<ModelRenderPass>(in, std::uint32_t(ModelRenderPass::MostlyOpaque));
    render.ambientBoost = in.read<bool>();
    render.doNotCastShadows = in.read<bool>();
    render.castTextureShadows = in.read<bool>();
    render.constantDirectionalLight = in.read<bool>();
    render.directionalLightScale = in.read<float>();
    render.noForcedFade = in.read<bool>();

    if (!std::isfinite(render.directionalLightScale) || render.directionalLightScale < 0.0f
        || render.directionalLightScale > 1.0f)
        throw std::runtime_error("Invalid directional light scale.");
    return render;
}

DefinitionNodeEntry readDefinitionNode(core::BinaryReader& in)
{
    DefinitionNodeEntry node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid definition node id.");

    const auto kind = in.read<std::uint8_t>();
    if (kind > kDefinitionNodeLast) throw std::runtime_error("Invalid definition node kind.");

    node.kind = DefinitionNode(kind);
    node.enabled = in.read<bool>();
    node.name = in.text();
    node.render = readRenderSettings(in);
    node.box[0] = readVector(in);
    node.box[1] = readVector(in);
    node.illum = readVector(in);
    node.illumBone = in.text();
    return node;
}

ModelDefinition readDefinition(core::BinaryReader& in)
{
    ModelDefinition d;
    d.name = in.text();
    d.surfaceProp = in.text();
    d.scale = in.read<float>();
    d.origin = readVector(in);
    d.rotationMode = readEnum<RotationMode>(in, std::uint32_t(RotationMode::UpZ));
    d.angles = readVector(in);
    d.archetype = readEnum<compile::Archetype>(in, std::uint32_t(compile::Archetype::Simple));
    d.eyePosition = readVector(in);
    d.eyeAutoHeight = in.read<bool>();

    d.weightFitPoses = in.read<std::int32_t>();
    if (d.weightFitPoses < 0 || d.weightFitPoses > pulse::limits::kMaxWeightFitPoses)
        throw std::runtime_error("Invalid weight fit pose count.");

    const auto cull = in.read<std::uint32_t>();
    if (cull > 1 + std::uint32_t(compile::BoneCullType::Skinned))
        throw std::runtime_error("Invalid bone cull method.");
    if (cull) d.boneCullMethod = compile::BoneCullType(cull - 1);

    const auto deflection = in.read<float>();
    if (std::isfinite(deflection)) d.eyeMaxDeflection = std::clamp(deflection, 0.0f, 89.0f);

    d.contents = in.read<std::int32_t>();
    d.rootBone = in.text();
    d.forcePhonemeCrossfade = in.read<bool>();
    return d;
}

// Sources.


SourceFile readSource(core::BinaryReader& in)
{
    SourceFile source;
    source.uid = in.read<Uid>();
    if (!source.uid) throw std::runtime_error("Invalid source id.");
    source.kind = readEnum<SourceKind>(in, std::uint32_t(SourceKind::Joints));
    source.path = in.text();
    source.modified = in.read<std::int64_t>();
    return source;
}

// Select box / select sphere, appended to both operation records in format 12.
source::SelectionVolume readVolume(core::BinaryReader& in)
{
    source::SelectionVolume volume;
    volume.center = readVector(in);
    volume.size = readVector(in);
    volume.angles = readVector(in);
    volume.radius = in.read<float>();
    return volume;
}

source::EditMeshOperation readOperation(core::BinaryReader& in)
{
    source::EditMeshOperation op;
    op.kind = readEnum<source::MeshOperation>(in, std::uint32_t(source::MeshOperation::SelectSphere));
    op.combine = readEnum<source::SelectionCombine>(in, std::uint32_t(source::SelectionCombine::Intersect));
    op.name = in.text();
    op.residualBone = in.text();
    op.channel = in.read<std::int32_t>();
    op.directionStream = in.text();
    op.weightStream = in.text();
    op.weightChannel = in.read<std::int32_t>();
    op.flipY = in.read<bool>();
    op.closeSeams = in.read<bool>();
    op.offset = readVector(in);
    op.angles = readVector(in);
    for (auto i = in.count(8); i; --i) op.materials.push_back(in.text());
    op.value = in.read<float>();
    op.thicknessClamp = in.read<float>();
    op.replaceSelection = in.read<bool>();
    op.hull = in.read<bool>();
    op.sharpEdges = in.read<bool>();
    op.selectChildren = in.read<bool>();
    op.contains = in.read<bool>();
    op.worldAxes = in.read<bool>();
    op.ignoreSelectWarn = in.read<bool>();
    op.volume = readVolume(in);
    return op;
}

source::EditSkeletonOperation readSkeletonOperation(core::BinaryReader& in)
{
    source::EditSkeletonOperation op;
    op.kind = readEnum<source::SkeletonOperation>(in, std::uint32_t(source::SkeletonOperation::SetParent));
    op.combine = readEnum<source::SelectionCombine>(in, std::uint32_t(source::SelectionCombine::Intersect));
    op.name = in.text();
    op.parent = in.text();
    op.origin = readVector(in);
    op.angles = readVector(in);
    op.scale = readVector(in);
    op.hasOrigin = in.read<bool>();
    op.hasAngles = in.read<bool>();
    op.worldAxes = in.read<bool>();
    op.absolute = in.read<bool>();
    op.affectChildren = in.read<bool>();
    op.affectMeshes = in.read<bool>();
    op.keepParents = in.read<bool>();
    op.selectNew = in.read<bool>();
    op.ignoreSelectWarn = in.read<bool>();
    op.volume = readVolume(in);
    for (auto i = in.count(8); i; --i) op.targets.push_back(in.text());
    op.smoothness = in.read<float>();
    op.centerize = in.read<bool>();
    return op;
}

source::MeshFilter readFilter(core::BinaryReader& in)
{
    source::MeshFilter filter;
    for (auto i = in.count(8); i; --i) filter.names.push_back({in.text(), false});
    filter.exclusive = in.read<bool>();

    for (auto i = in.count(12); i; --i) {
        source::MeshFilter::TagEntry entry;
        entry.name = in.text();
        entry.tag = in.read<std::int32_t>();
        filter.tags.push_back(std::move(entry));
    }

    for (auto i = in.count(16); i; --i) {
        source::MeshFilter::EditStream stream;
        stream.name = in.text();
        stream.component = in.read<std::int32_t>();
        stream.kind = readEnum<source::EditStreamKind>(in, std::uint32_t(source::EditStreamKind::Channel));
        filter.editStreams.push_back(std::move(stream));
    }

    filter.keepMeshIdentity = in.read<bool>();
    filter.selectMeshStreams = in.read<bool>();
    return filter;
}

MeshOperationNode readMeshOperationNode(core::BinaryReader& in)
{
    MeshOperationNode op;
    op.uid = in.read<Uid>();
    if (!op.uid) throw std::runtime_error("Invalid mesh operation id.");
    op.enabled = in.read<bool>();
    static_cast<source::EditMeshOperation&>(op) = readOperation(in);
    return op;
}

SkeletonOperationNode readSkeletonOperationNode(core::BinaryReader& in)
{
    SkeletonOperationNode op;
    op.uid = in.read<Uid>();
    if (!op.uid) throw std::runtime_error("Invalid skeleton operation id.");
    op.enabled = in.read<bool>();
    static_cast<source::EditSkeletonOperation&>(op) = readSkeletonOperation(in);
    return op;
}

// A Mesh Stack Operation or Skeleton Stack Operation, under its mesh or in a band.
MeshEditBlock readEditBlock(core::BinaryReader& in)
{
    MeshEditBlock block;
    block.uid = in.read<Uid>();
    if (!block.uid) throw std::runtime_error("Invalid mesh edit id.");
    block.enabled = in.read<bool>();
    block.ignoreSelectWarn = in.read<bool>();
    block.skeleton = in.read<bool>();
    block.editorName = in.text();
    block.startNoneSelection = in.read<bool>();
    return block;
}

MeshMorphNode readMeshMorph(core::BinaryReader& in)
{
    MeshMorphNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid morph parameter id.");
    node.enabled = in.read<bool>();
    node.skipMorphs = in.read<bool>();
    node.ignoreMorphNormals = in.read<bool>();
    return node;
}

MeshSimplifyNode readMeshSimplify(core::BinaryReader& in)
{
    MeshSimplifyNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid mesh simplify id.");
    node.enabled = in.read<bool>();
    node.skeletalAware = in.read<bool>();
    for (auto i = in.count(8); i; --i) {
        const auto factor = in.read<float>();
        node.decimates.emplace_back(factor, in.read<std::int32_t>());
    }
    for (auto i = in.count(12); i; --i) {
        source::MeshFilter::TagEntry entry;
        entry.name = in.text();
        entry.tag = in.read<std::int32_t>();
        node.tags.push_back(std::move(entry));
    }
    return node;
}

// The mesh's own edits, morph params and simplify nodes are rows under it.
MeshEntry readMesh(core::BinaryReader& in)
{
    MeshEntry mesh;
    mesh.uid = in.read<Uid>();
    if (!mesh.uid) throw std::runtime_error("Invalid mesh id.");
    mesh.source = in.read<Uid>();

    auto& edit = mesh.edit;
    edit.name = in.text();
    edit.filter = readFilter(in);
    mesh.enabled = in.read<bool>();
    mesh.importScale = in.read<float>();
    return mesh;
}

MeshEditNode readMeshEditNode(core::BinaryReader& in)
{
    MeshEditNode node;
    static_cast<MeshEditBlock&>(node) = readEditBlock(in);
    return node;
}

ModelGroupChoice readGroupChoice(core::BinaryReader& in)
{
    ModelGroupChoice choice;
    choice.uid = in.read<Uid>();
    if (!choice.uid) throw std::runtime_error("Invalid group choice id.");
    choice.enabled = in.read<bool>();
    choice.name = in.text();
    for (auto meshes = in.count(8); meshes; --meshes) choice.meshes.push_back(in.read<Uid>());
    return choice;
}

ModelGroup readGroup(core::BinaryReader& in)
{
    ModelGroup group;
    group.uid = in.read<Uid>();
    if (!group.uid) throw std::runtime_error("Invalid group id.");
    group.name = in.text();
    group.enabled = in.read<bool>();
    return group;
}

// A pair must be complete and name its material once.
std::vector<MaterialRule> readReplacements(core::BinaryReader& in, const char* error)
{
    std::vector<MaterialRule> rules;
    for (auto count = in.count(16); count; --count) {
        MaterialRule rule;
        rule.from = in.text();
        rule.to = in.text();
        const bool listed = std::ranges::any_of(rules, [&](const MaterialRule& other) {
            return other.from == rule.from;
        });
        if (!rule.complete() || listed) throw std::runtime_error(error);
        rules.push_back(std::move(rule));
    }
    return rules;
}

TextureGroup readTextureGroup(core::BinaryReader& in)
{
    TextureGroup group;
    group.uid = in.read<Uid>();
    if (!group.uid) throw std::runtime_error("Invalid texture group id.");
    group.name = in.text();
    group.enabled = in.read<bool>();
    group.replacements = readReplacements(in, "Invalid texture group replacement.");
    return group;
}

BoneDefinition readBoneDefinition(core::BinaryReader& in)
{
    BoneDefinition bone;
    bone.uid = in.read<Uid>();
    if (!bone.uid) throw std::runtime_error("Invalid bone definition id.");

    bone.legacyName = in.text();
    bone.enabled = in.read<bool>();
    bone.bone = in.text();

    auto& bind = bone.bind;
    bind.parent = in.text();
    bind.origin = readVector(in);
    bind.angles = readVector(in);
    bind.unlocked = in.read<bool>();
    bone.poseSet = in.read<bool>();

    for (const auto& v : {bind.origin, bind.angles})
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
            throw std::runtime_error("Invalid bone transform.");
    return bone;
}

BoneFlagNode readBoneFlag(core::BinaryReader& in)
{
    BoneFlagNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid bone flag id.");

    node.enabled = in.read<bool>();
    node.bone = in.text();
    node.kind = readEnum<BoneFlag>(in, std::uint32_t(BoneFlag::AlwaysCollapse));
    return node;
}

BoneContentsNode readBoneContents(core::BinaryReader& in)
{
    BoneContentsNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid bone contents id.");

    node.enabled = in.read<bool>();
    node.bone = in.text();
    node.contents = in.read<std::int32_t>();
    return node;
}

RealignNode readRealign(core::BinaryReader& in)
{
    RealignNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid realign id.");

    node.name = in.text();
    node.enabled = in.read<bool>();
    node.bone = in.text();

    auto& edit = node.edit;
    edit.hasOrigin = in.read<bool>();
    edit.hasAngles = in.read<bool>();
    edit.origin = readVector(in);
    edit.angles = readVector(in);
    edit.worldAxes = in.read<bool>();
    edit.absolute = in.read<bool>();
    edit.affectChildren = in.read<bool>();
    edit.ignoreAnimation = in.read<bool>();

    for (const auto& v : {edit.origin, edit.angles})
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
            throw std::runtime_error("Invalid realign transform.");
    return node;
}

Attachment readAttachment(core::BinaryReader& in)
{
    Attachment attachment;
    attachment.uid = in.read<Uid>();
    attachment.name = in.text();
    attachment.enabled = in.read<bool>();
    attachment.bone = in.text();
    attachment.origin = readVector(in);
    attachment.angles = readVector(in);
    attachment.anglesSet = in.read<bool>();
    attachment.absolute = in.read<bool>();
    attachment.rigid = in.read<bool>();
    attachment.worldAlign = in.read<bool>();
    attachment.declare = in.read<bool>();
    if (!attachment.uid) throw std::runtime_error("Invalid attachment ID.");
    return attachment;
}

SetBindPoseNode readSetBindPose(core::BinaryReader& in)
{
    SetBindPoseNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid Set Bind Pose ID.");

    node.enabled = in.read<bool>();
    node.mode = readEnum<BindPoseMode>(in, std::uint32_t(BindPoseMode::Pose));
    node.source = in.read<Uid>();
    node.clip = in.text();
    node.frame = in.read<int>();
    node.meshOnly = in.read<bool>();

    const auto count = in.read<std::uint64_t>();
    for (std::uint64_t i = 0; i < count; ++i) {
        auto& bone = node.bones.emplace_back();
        bone.bone = in.text();
        bone.position = readVector(in);
        bone.angles = readVector(in);
        for (const auto& v : {bone.position, bone.angles})
            if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
                throw std::runtime_error("Invalid Set Bind Pose transform.");
    }
    return node;
}

SetFlexNode readSetFlex(core::BinaryReader& in)
{
    SetFlexNode node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid Set Flex ID.");

    node.enabled = in.read<bool>();
    node.morph = in.text();
    node.strength = in.read<float>();
    if (!std::isfinite(node.strength)) throw std::runtime_error("Invalid Set Flex strength.");
    return node;
}

JiggleChainOptimize readJiggleChainOptimize(core::BinaryReader& in)
{
    JiggleChainOptimize node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid Jigglebone Chain Optimize ID.");

    node.enabled = node.userEnabled = in.read<bool>();
    node.outputBones = in.read<std::int32_t>();
    return node;
}

EyelidNode readEyelid(core::BinaryReader& in)
{
    EyelidNode eyelid;
    eyelid.uid = in.read<Uid>();
    eyelid.name = in.text();
    eyelid.enabled = in.read<bool>();
    eyelid.type = readEnum<EyelidType>(in, std::uint32_t(EyelidType::Lower));
    eyelid.rightEye = in.text();
    eyelid.leftEye = in.text();
    for (auto& pose : eyelid.poses) {
        pose.morph = in.text();
        pose.height = in.read<float>();
        if (!std::isfinite(pose.height)) throw std::runtime_error("Invalid eyelid value.");
    }
    eyelid.split = in.read<float>();
    if (!eyelid.uid) throw std::runtime_error("Invalid eyelid ID.");
    if (!std::isfinite(eyelid.split)) throw std::runtime_error("Invalid eyelid value.");

    return eyelid;
}

Eyeball readEyeball(core::BinaryReader& in)
{
    Eyeball eyeball;
    eyeball.uid = in.read<Uid>();
    eyeball.name = in.text();
    eyeball.enabled = in.read<bool>();
    eyeball.bone = in.text();
    eyeball.material = in.text();
    eyeball.origin = readVector(in);
    eyeball.center = in.read<bool>();
    eyeball.diameter = in.read<float>();
    eyeball.angle = in.read<float>();
    eyeball.pupilScale = in.read<float>();
    if (!eyeball.uid) throw std::runtime_error("Invalid eyeball ID.");


    for (const auto value : {eyeball.diameter, eyeball.angle, eyeball.pupilScale})
        if (!std::isfinite(value)) throw std::runtime_error("Invalid eyeball value.");
    return eyeball;
}

PrefabNode readPrefab(core::BinaryReader& in)
{
    PrefabNode node;
    node.uid = in.read<Uid>();
    node.name = in.text();
    node.enabled = in.read<bool>();
    node.kind = readEnum<PrefabKind>(in, std::uint32_t(PrefabKind::Assembly));
    node.source = in.read<Uid>();
    node.jigglebones = in.read<bool>();
    node.proceduralbones = in.read<bool>();
    node.hitboxes = in.read<bool>();
    node.attachments = in.read<bool>();
    node.path = in.text();
    node.importType = readEnum<PrefabImportType>(in, std::uint32_t(PrefabImportType::First));
    if (!node.uid) throw std::runtime_error("Invalid prefab ID.");
    return node;
}

// A Trigger row of a Driver procedural bone: the fields the bone's record would spread over its own.
ProceduralTrigger readTrigger(core::BinaryReader& in)
{
    ProceduralTrigger trigger;
    trigger.tolerance = in.read<float>();
    trigger.driverAngles = readVector(in);
    trigger.helperAngles = readVector(in);
    trigger.helperPosition = readVector(in);
    trigger.enabled = in.read<bool>();
    trigger.kind = readEnum<TriggerKind>(in, std::uint32_t(TriggerKind::Twist));
    trigger.twistAxis = readEnum<TwistAxis>(in, std::uint32_t(TwistAxis::Z));
    trigger.twistAngle = in.read<float>();
    if (!std::isfinite(trigger.twistAngle)) throw std::runtime_error("Invalid twist angle.");
    trigger.invertHelperTwist = in.read<bool>();
    for (auto remaining = in.count(6 * sizeof(float)); remaining; --remaining)
        trigger.additionalPoses.push_back({readVector(in), readVector(in)});
    trigger.twistHelpers = in.read<bool>();
    return trigger;
}

HitboxSetRename readHitboxRename(core::BinaryReader& in)
{
    HitboxSetRename rename;
    rename.uid = in.read<Uid>();
    if (!rename.uid) throw std::runtime_error("Invalid hitbox set rename ID.");
    rename.enabled = in.read<bool>();
    rename.from = in.text();
    rename.to = in.text();
    return rename;
}

std::vector<std::string> readStrings(core::BinaryReader& in)
{
    std::vector<std::string> values;
    for (auto count = in.count(8); count; --count) values.push_back(in.text());
    return values;
}

LodNode readLod(core::BinaryReader& in)
{
    LodNode node;
    node.uid = in.read<Uid>();
    node.name = in.text();
    node.enabled = in.read<bool>();
    node.shadow = in.read<bool>();
    node.switchValue = in.read<float>();
    node.facial = in.read<bool>();
    node.shadowMaterials = in.read<bool>();
    if (!node.uid) throw std::runtime_error("Invalid LOD ID.");

    auto& s = node.simplify;
    s.targetTriangles = in.read<float>();
    s.maxError = in.read<float>();
    s.attributeAware = in.read<bool>();
    s.normalWeight = in.read<float>();
    s.uvWeight = in.read<float>();
    s.jointWeight = in.read<float>();
    s.regularize = readEnum<source::Regularize>(in, std::uint32_t(source::Regularize::Normal));
    s.recomputeVertices = in.read<bool>();
    s.prunePieces = in.read<bool>();
    s.removeSmallComponents = in.read<bool>();
    s.removeCoplanarIslands = in.read<bool>();
    s.weldVertices = in.read<bool>();
    s.weldTolerance = in.read<float>();
    node.visualizeEdges = in.read<bool>();
    s.acrossSeams = in.read<bool>();
    s.lockBorder = in.read<bool>();

    for (auto count = in.count(12); count; --count) {
        auto& component = node.removeComponents.emplace_back();
        component.kind = readEnum<LodComponentKind>(in, std::uint32_t(LodComponentKind::Mesh));
        component.name = in.text();
    }

    for (const auto value : {node.switchValue, s.targetTriangles, s.maxError, s.normalWeight, s.uvWeight, s.jointWeight,
                             s.weldTolerance})
        if (!std::isfinite(value)) throw std::runtime_error("Invalid LOD value.");
    return node;
}

LodSettings readLodSettings(core::BinaryReader& in)
{
    LodSettings settings;
    settings.minLod = std::clamp(in.read<std::int32_t>(), 0, limits::kMaxNumLods);
    settings.allowRootLods = std::clamp(in.read<std::int32_t>(), 0, 255);
    return settings;
}

void requireFinite(std::initializer_list<float> values)
{
    for (const float value : values)
        if (!std::isfinite(value)) throw std::runtime_error("Invalid animation value.");
}

AnimIkRule readIkRule(core::BinaryReader& in)
{
    AnimIkRule rule;
    rule.chain = in.text();
    rule.type = in.text();
    rule.touchBone = in.text();
    rule.attachment = in.text();
    rule.height = in.read<float>();
    rule.floor = in.read<float>();
    rule.radius = in.read<float>();
    rule.heightSet = in.read<bool>();
    rule.floorSet = in.read<bool>();
    rule.radiusSet = in.read<bool>();
    rule.slot = in.read<std::int32_t>();
    rule.slotSet = in.read<bool>();
    rule.contact = in.read<std::int32_t>();
    rule.startframe = in.read<std::int32_t>();
    rule.peakframe = in.read<std::int32_t>();
    rule.tailframe = in.read<std::int32_t>();
    rule.endframe = in.read<std::int32_t>();
    rule.usesequence = in.read<bool>();
    rule.usesource = in.read<bool>();
    rule.fakeorigin = readVector(in);
    rule.fakerotate = readVector(in);
    rule.fakeoriginSet = in.read<bool>();
    rule.fakerotateSet = in.read<bool>();
    rule.autosteps = in.read<bool>();
    rule.autostepsCount = in.read<std::int32_t>();
    rule.autostepsBone = in.text();
    requireFinite({rule.height, rule.floor, rule.radius, rule.fakeorigin.x, rule.fakeorigin.y, rule.fakeorigin.z,
                   rule.fakerotate.x, rule.fakerotate.y, rule.fakerotate.z});
    return rule;
}

AnimProps readAnimProps(core::BinaryReader& in)
{
    AnimProps props;
    props.fps = in.read<float>();
    props.loop = in.read<bool>();
    props.snap = in.read<bool>();
    props.post = in.read<bool>();
    props.noForceLoop = in.read<bool>();
    props.fudgeLoop = in.read<bool>();
    props.noAutoIk = in.read<bool>();
    in.read<bool>(); // unused slot
    props.ignoreScale = in.read<bool>();
    props.startLoop = in.read<std::int32_t>();
    props.startLoopPercent = in.read<float>();
    props.motionType = in.read<std::int32_t>();
    props.motionRollback = in.read<float>();
    props.numFrames = in.read<std::int32_t>();
    props.originSet = in.read<bool>();
    props.origin = readVector(in);
    props.anglesSet = in.read<bool>();
    props.angles = readVector(in);
    props.scale = in.read<float>();
    props.disableAnimBlocks = in.read<bool>();
    props.firstSectionLocal = in.read<bool>();
    props.noStallFrames = in.read<float>();
    // Records only grow at the end, so list slots whose entries are nodes now stay, always empty.
    for (auto remaining = in.count(8); remaining; --remaining) in.text();
    requireFinite({props.fps, props.startLoopPercent, props.motionRollback, props.origin.x, props.origin.y, props.origin.z,
                   props.angles.x, props.angles.y, props.angles.z, props.scale, props.noStallFrames});
    return props;
}

AnimCommand readAnimCommand(core::BinaryReader& in)
{
    AnimCommand cmd;
    cmd.kind = readEnum<AnimCommand::Kind>(in, std::uint32_t(AnimCommand::DiscardChannels));
    cmd.name = in.text();
    cmd.frame = in.read<std::int32_t>();
    cmd.numframes = in.read<std::int32_t>();
    cmd.presubtract = in.read<bool>();
    cmd.fixupStart = in.read<std::int32_t>();
    cmd.fixupEnd = in.read<std::int32_t>();
    cmd.angle = in.read<float>();
    cmd.alignBone = in.text();
    cmd.motiontype = in.read<std::int32_t>();
    cmd.srcframe = in.read<std::int32_t>();
    cmd.destframe = in.read<std::int32_t>();
    cmd.driverAxis = in.read<std::int32_t>();
    cmd.driverValue = in.read<float>();
    cmd.driverAll = in.read<bool>();
    cmd.driverStart = in.read<std::int32_t>();
    cmd.driverPeak = in.read<std::int32_t>();
    cmd.driverTail = in.read<std::int32_t>();
    cmd.driverEnd = in.read<std::int32_t>();
    cmd.matchPre = in.read<std::int32_t>();
    cmd.matchPost = in.read<std::int32_t>();
    cmd.motionEndFrame = in.read<std::int32_t>();
    cmd.worldLoops = in.read<bool>();
    cmd.copyBindPose = in.read<bool>();
    cmd.copyEndFrame = in.read<std::int32_t>();
    cmd.fadeIn = in.read<float>();
    cmd.fadeOut = in.read<float>();
    cmd.copyPos = in.read<bool>();
    cmd.copyRot = in.read<bool>();
    cmd.xform.bone = in.text();
    cmd.xform.origin = readVector(in);
    cmd.xform.angles.x = in.read<float>();
    cmd.xform.angles.y = in.read<float>();
    cmd.xform.angles.z = in.read<float>();
    cmd.xform.originSet = in.read<bool>();
    cmd.xform.anglesSet = in.read<bool>();
    core::parseRecord(in.text(), [&](core::BinaryReader& record) { cmd.ikfixup = readIkRule(record); });
    cmd.derivativeScale = in.read<float>();
    cmd.keepDuration = in.read<bool>();
    cmd.splineDelta = in.read<bool>();
    cmd.compressFrames = in.read<std::int32_t>();
    cmd.counterHasTarget = in.read<bool>();
    cmd.counterAngles = readVector(in);
    cmd.forceDoPos = in.read<bool>();
    cmd.forceDoRot = in.read<bool>();
    cmd.forceRotLocal = in.read<bool>();
    cmd.forcePos = readVector(in);
    cmd.forceRot = readVector(in);
    for (auto remaining = in.count(8); remaining; --remaining) {
        compile::ChannelDiscard discard;
        discard.bone = in.text();
        discard.posAxes = in.read<std::int32_t>();
        discard.rotAxes = in.read<std::int32_t>();
        discard.wholeBone = in.read<bool>();
        cmd.discards.push_back(std::move(discard));
    }
    requireFinite({cmd.angle, cmd.driverValue, cmd.fadeIn, cmd.fadeOut, cmd.xform.origin.x, cmd.xform.origin.y,
                   cmd.xform.origin.z, cmd.xform.angles.x, cmd.xform.angles.y, cmd.xform.angles.z, cmd.derivativeScale,
                   cmd.counterAngles.x, cmd.counterAngles.y, cmd.counterAngles.z, cmd.forcePos.x, cmd.forcePos.y,
                   cmd.forcePos.z, cmd.forceRot.x, cmd.forceRot.y, cmd.forceRot.z});
    return cmd;
}

AnimSequenceData readAnimSequence(core::BinaryReader& in)
{
    AnimSequenceData data;
    data.anim = readAnimProps(in);
    data.activity = in.text();
    data.activityWeight = in.read<std::int32_t>();
    readStrings(in);
    data.hidden = in.read<bool>();
    data.autoPlay = in.read<bool>();
    data.realTime = in.read<bool>();
    data.snap = in.read<bool>();
    data.post = in.read<bool>();
    data.worldSpace = in.read<bool>();
    data.worldRelative = in.read<bool>();
    data.delta = readEnum<AnimDeltaMode>(in, std::uint32_t(AnimDeltaMode::PreDelta));
    data.fadeIn = in.read<float>();
    data.fadeOut = in.read<float>();
    data.exitPhase = in.read<float>();
    data.poseCycle = in.text();
    data.rootDriver = in.text();
    data.entryNode = in.text();
    data.exitNode = in.text();
    data.reversible = in.read<bool>();

    for (auto remaining = in.count(8); remaining; --remaining) {
        compile::SeqEvent event;
        event.name = in.text();
        event.frame = in.read<std::int32_t>();
        event.options = in.text();
        data.events.push_back(std::move(event));
    }
    for (auto remaining = in.count(8); remaining; --remaining) {
        compile::SeqAnimTag tag;
        tag.name = in.text();
        tag.cycle = in.read<float>();
        data.animTags.push_back(std::move(tag));
    }
    for (auto remaining = in.count(8); remaining; --remaining) {
        in.text();
        in.read<float>();
        in.read<float>();
    }

    requireFinite({data.fadeIn, data.fadeOut, data.exitPhase});
    for (const auto& tag : data.animTags) requireFinite({tag.cycle});
    return data;
}

std::vector<AnimGraphSocket> readGraphSockets(core::BinaryReader& in)
{
    std::vector<AnimGraphSocket> sockets;
    for (auto remaining = in.count(8); remaining; --remaining) {
        AnimGraphSocket socket;
        socket.name = in.text();
        socket.kind = readEnum<AnimSocket>(in, std::uint32_t(AnimSocket::Any));
        sockets.push_back(std::move(socket));
    }
    return sockets;
}

AnimNode readAnimNode(core::BinaryReader& in)
{
    AnimNode node;
    node.uid = in.read<Uid>();
    node.type = readEnum<AnimNodeType>(in, std::uint32_t(AnimNodeType::Frame));
    node.x = in.read<float>();
    node.y = in.read<float>();
    node.muted = in.read<bool>();
    node.collapsed = in.read<bool>();
    node.name = in.text();
    if (!node.uid) throw std::runtime_error("Invalid animation node ID.");
    requireFinite({node.x, node.y});

    switch (node.type) {
    case AnimNodeType::Out:
        break;
    case AnimNodeType::Clip:
        node.clip.source = in.read<Uid>();
        node.clip.clip = in.text();
        node.clip.bindPose = in.read<bool>();
        node.clip.startFrame = in.read<std::int32_t>();
        node.clip.endFrame = in.read<std::int32_t>();
        break;
    case AnimNodeType::Animation:
        node.animation = readAnimProps(in);
        break;
    case AnimNodeType::Sequence:
        node.sequence = readAnimSequence(in);
        in.text();
        break;
    case AnimNodeType::WeightList:
        for (auto remaining = in.count(8); remaining; --remaining) {
            AnimWeightEntry entry;
            entry.bone = in.text();
            entry.weight = in.read<float>();
            entry.posWeight = in.read<float>();
            entry.posSet = in.read<bool>();
            requireFinite({entry.weight, entry.posWeight});
            node.weights.entries.push_back(std::move(entry));
        }
        break;
    case AnimNodeType::Command:
        node.command = readAnimCommand(in);
        break;
    case AnimNodeType::Blend:
        node.blend.axes = std::clamp(in.read<std::int32_t>(), 1, 2);
        for (auto& axis : node.blend.axis) {
            axis.name = in.text();
            axis.min = in.read<float>();
            axis.max = in.read<float>();
            axis.wrap = in.read<bool>();
            axis.loop = in.read<float>();
            axis.calc = in.read<bool>();
            axis.attachment = in.text();
            axis.control = in.read<std::int32_t>();
            requireFinite({axis.min, axis.max, axis.loop});
        }
        node.blend.blendWidth = in.read<std::int32_t>();
        node.blend.reference = in.text();
        node.blend.compare = in.text();
        node.blend.center = in.text();
        break;
    case AnimNodeType::Walk:
        node.walk.xName = in.text();
        node.walk.yName = in.text();
        node.walk.min = in.read<float>();
        node.walk.max = in.read<float>();
        node.walk.swapAxes = in.read<bool>();
        requireFinite({node.walk.min, node.walk.max});
        break;
    case AnimNodeType::Layer:
        node.layer.add = in.read<bool>();
        node.layer.start = in.read<float>();
        node.layer.peak = in.read<float>();
        node.layer.tail = in.read<float>();
        node.layer.end = in.read<float>();
        node.layer.xfade = in.read<bool>();
        node.layer.spline = in.read<bool>();
        node.layer.noBlend = in.read<bool>();
        node.layer.local = in.read<bool>();
        node.layer.usePose = in.read<bool>();
        node.layer.poseParameter = in.text();
        requireFinite({node.layer.start, node.layer.peak, node.layer.tail, node.layer.end});
        break;
    case AnimNodeType::PoseParam:
    case AnimNodeType::ActivityModifier:
    case AnimNodeType::IncludeModel:
    case AnimNodeType::DeclareSequence:
    case AnimNodeType::DeclareAnimation:
        break;
    case AnimNodeType::KeyValues:
        node.text = in.text();
        break;
    case AnimNodeType::IkLock:
        node.ikLock.name = in.text();
        node.ikLock.flPosWeight = in.read<float>();
        node.ikLock.flLocalQWeight = in.read<float>();
        requireFinite({node.ikLock.flPosWeight, node.ikLock.flLocalQWeight});
        break;
    case AnimNodeType::IkRule:
        core::parseRecord(in.text(), [&](core::BinaryReader& record) { node.ikRule = readIkRule(record); });
        break;
    case AnimNodeType::PrefabOut:
        for (auto remaining = in.count(4); remaining; --remaining) node.prefabOuts.push_back(in.read<std::int32_t>());
        break;
    case AnimNodeType::Subgraph:
        node.graphInputs = readGraphSockets(in);
        node.graphOutputs = readGraphSockets(in);
        break;
    case AnimNodeType::GraphInput:
    case AnimNodeType::GraphOutput:
        break;
    case AnimNodeType::Frame:
        node.width = in.read<float>();
        node.height = in.read<float>();
        requireFinite({node.width, node.height});
        break;
    }
    node.parent = in.read<Uid>();
    return node;
}

AnimPoseParameter readPoseParameter(core::BinaryReader& in)
{
    AnimPoseParameter param;
    param.uid = in.read<Uid>();
    param.name = in.text();
    param.min = in.read<float>();
    param.max = in.read<float>();
    if (!param.uid) throw std::runtime_error("Invalid pose parameter ID.");
    requireFinite({param.min, param.max});
    return param;
}

AnimLink readAnimLink(core::BinaryReader& in)
{
    AnimLink link;
    link.from = in.read<Uid>();
    link.fromSocket = in.read<std::int32_t>();
    link.to = in.read<Uid>();
    link.toSocket = in.read<std::int32_t>();
    if (!link.from || !link.to || link.fromSocket < 0 || link.toSocket < 0) throw std::runtime_error("Invalid animation link.");
    return link;
}

FlexNode readFlexNode(core::BinaryReader& in)
{
    FlexNode node;
    node.uid = in.read<Uid>();
    node.type = readEnum<FlexNodeType>(in, std::uint32_t(FlexNodeType::PortalReceive));
    node.x = in.read<float>();
    node.y = in.read<float>();
    node.muted = in.read<bool>();
    node.collapsed = in.read<bool>();
    node.parent = in.read<Uid>();
    node.name = in.text();
    node.group = in.text();
    node.min = in.read<float>();
    node.max = in.read<float>();
    for (float& value : node.values) value = in.read<float>();
    node.width = in.read<float>();
    node.height = in.read<float>();
    node.stereo = in.read<bool>();
    node.mode = std::clamp(in.read<std::int32_t>(), 0, 5);
    if (!node.uid) throw std::runtime_error("Invalid flex node ID.");

    for (const auto value : {node.x, node.y, node.min, node.max, node.width, node.height})
        if (!std::isfinite(value)) throw std::runtime_error("Invalid flex node value.");
    for (const float value : node.values)
        if (!std::isfinite(value)) throw std::runtime_error("Invalid flex node value.");
    return node;
}

FlexLink readFlexLink(core::BinaryReader& in)
{
    FlexLink link;
    link.from = in.read<Uid>();
    link.fromSocket = in.read<std::int32_t>();
    link.to = in.read<Uid>();
    link.toSocket = in.read<std::int32_t>();
    if (!link.from || !link.to || link.fromSocket < 0 || link.toSocket < 0) throw std::runtime_error("Invalid flex link.");
    return link;
}

Hitbox readHitbox(core::BinaryReader& in)
{
    Hitbox hitbox;
    hitbox.uid = in.read<Uid>();
    hitbox.name = in.text();
    hitbox.enabled = in.read<bool>();
    hitbox.bone = in.text();
    hitbox.group = in.read<std::int32_t>();
    hitbox.capsule = in.read<bool>();
    hitbox.min = readVector(in);
    hitbox.max = readVector(in);
    hitbox.angles = readVector(in);
    hitbox.radius = in.read<float>();
    if (!hitbox.uid || !std::isfinite(hitbox.radius) || hitbox.radius <= 0)
        throw std::runtime_error("Invalid hitbox.");
    for (const auto& value : {hitbox.min, hitbox.max, hitbox.angles})
        if (!std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z))
            throw std::runtime_error("Invalid hitbox transform.");
    return hitbox;
}

HitboxSet readHitboxSet(core::BinaryReader& in)
{
    HitboxSet set;
    set.uid = in.read<Uid>();
    set.name = in.text();
    set.enabled = in.read<bool>();
    if (!set.uid) throw std::runtime_error("Invalid hitbox set ID.");
    return set;
}

PhysicsSettings readPhysicsSettings(core::BinaryReader& in)
{
    PhysicsSettings settings;
    settings.rootBone = in.text();
    settings.fileName = in.text();
    settings.massCenter = readVector(in);
    settings.mass = in.read<float>();
    settings.damping = in.read<float>();
    settings.rotationDamping = in.read<float>();
    settings.inertia = in.read<float>();
    settings.drag = in.read<float>();
    settings.weldPosition = in.read<float>();
    settings.weldNormal = in.read<float>();
    settings.autoMass = in.read<bool>();
    settings.massCenterSet = in.read<bool>();
    settings.noSelfCollisions = in.read<bool>();
    settings.assumeWorldSpace = in.read<bool>();
    settings.animatedFriction = in.read<bool>();
    settings.frictionMin = in.read<int>();
    settings.frictionMax = in.read<int>();
    settings.frictionIn = in.read<float>();
    settings.frictionOut = in.read<float>();
    settings.frictionHold = in.read<float>();
    return settings;
}

PhysicsShape readPhysicsShape(core::BinaryReader& in)
{
    PhysicsShape shape;
    shape.type = readEnum<PhysicsShapeType>(in, std::uint32_t(PhysicsShapeType::FromRender));
    shape.bone = in.text();
    shape.min = readVector(in);
    shape.max = readVector(in);
    shape.angles = readVector(in);
    shape.center = readVector(in);
    shape.radius = in.read<float>();
    shape.endRadius = in.read<float>();
    shape.segments = in.read<int>();

    shape.source = in.read<Uid>();
    shape.renderMesh = in.text();
    shape.offsetOrigin = readVector(in);
    shape.offsetAngles = readVector(in);
    shape.importScale = in.read<float>();
    shape.importType = readEnum<compile::PhysicsImportType>(in, std::uint32_t(compile::PhysicsImportType::OneBoneOnly));
    shape.maxConvex = std::clamp(in.read<int>(), 1, limits::kMaxConvexPieces);
    shape.concave = in.read<bool>();
    shape.remove2d = in.read<bool>();
    shape.decimationFactor = in.read<float>();
    shape.concavity = in.read<float>();
    shape.cullWeight = in.read<float>();
    shape.maxHulls = std::clamp(in.read<int>(), 0, limits::kMaxConvexPieces);
    shape.maxDepth = in.read<int>();
    for (auto* list : {&shape.extraBones, &shape.excludedMeshes})
        for (auto remaining = in.count(8); remaining; --remaining) list->push_back(in.text());
    shape.merge = in.read<bool>();
    return shape;
}

template<class Settings, class Visit>
void visitJiggleFloats(Settings& jiggle, Visit visit)
{
    for (auto* value : {&jiggle.length, &jiggle.tipMass, &jiggle.yawStiffness, &jiggle.yawDamping,
                        &jiggle.pitchStiffness, &jiggle.pitchDamping, &jiggle.alongStiffness, &jiggle.alongDamping,
                        &jiggle.yawFriction, &jiggle.yawBounce, &jiggle.pitchFriction, &jiggle.pitchBounce,
                        &jiggle.angleLimit, &jiggle.minYaw, &jiggle.maxYaw, &jiggle.minPitch, &jiggle.maxPitch,
                        &jiggle.baseMass, &jiggle.baseStiffness, &jiggle.baseDamping,
                        &jiggle.baseMinLeft, &jiggle.baseMaxLeft, &jiggle.baseLeftFriction,
                        &jiggle.baseMinUp, &jiggle.baseMaxUp, &jiggle.baseUpFriction,
                        &jiggle.baseMinForward, &jiggle.baseMaxForward, &jiggle.baseForwardFriction,
                        &jiggle.boingImpactSpeed, &jiggle.boingImpactAngle, &jiggle.boingDampingRate,
                        &jiggle.boingFrequency, &jiggle.boingAmplitude})
        visit(*value);
}


BoneMarkupNode readBoneMarkup(core::BinaryReader& in)
{
    BoneMarkupNode node;
    node.uid = in.read<Uid>();
    node.bone = in.text();
    node.enabled = in.read<bool>();
    if (!node.uid) throw std::runtime_error("Invalid bone markup ID.");

    switch (readEnum<BoneMarkupKind>(in, std::uint32_t(BoneMarkupKind::Ik))) {
    case BoneMarkupKind::Jiggle: {
        auto& jiggle = node.value.emplace<JiggleSettings>();
        jiggle.style = readEnum<JiggleStyle>(in, std::uint32_t(JiggleStyle::None));
        jiggle.base = readEnum<JiggleBase>(in, std::uint32_t(JiggleBase::Boing));
        jiggle.lengthFlex = in.read<bool>();
        jiggle.angleConstraint = in.read<bool>();
        jiggle.yawConstraint = in.read<bool>();
        jiggle.pitchConstraint = in.read<bool>();
        jiggle.baseLeftConstraint = in.read<bool>();
        jiggle.baseUpConstraint = in.read<bool>();
        jiggle.baseForwardConstraint = in.read<bool>();
        visitJiggleFloats(jiggle, [&](float& value) { value = in.read<float>(); });
        break;
    }
    case BoneMarkupKind::Procedural: {
        auto& procedural = node.value.emplace<ProceduralSettings>();
        procedural.mode = readEnum<ProceduralMode>(in, std::uint32_t(ProceduralMode::AimAt));
        procedural.driver = in.text();
        procedural.local = in.read<bool>();
        procedural.basePosition = readVector(in);
        for (auto remaining = in.count(4 + 3 * 12); remaining; --remaining) {
            ProceduralTrigger trigger;
            trigger.tolerance = in.read<float>();
            trigger.driverAngles = readVector(in);
            trigger.helperAngles = readVector(in);
            trigger.helperPosition = readVector(in);
            procedural.triggers.push_back(trigger);
        }
        procedural.target = in.text();
        procedural.up = readVector(in);
        procedural.aim = readVector(in);

        procedural.influenceInput = in.read<float>();
        procedural.influenceOutput = in.read<float>();
        if (!(procedural.influenceInput > 0.0f)) procedural.influenceInput = 1.0f;
        if (!(procedural.influenceOutput >= 0.0f)) procedural.influenceOutput = 1.0f;

        for (auto& trigger : procedural.triggers) trigger.enabled = in.read<bool>();
        for (auto& trigger : procedural.triggers) {
            trigger.kind = readEnum<TriggerKind>(in, std::uint32_t(TriggerKind::Twist));
            trigger.twistAxis = readEnum<TwistAxis>(in, std::uint32_t(TwistAxis::Z));
            trigger.twistAngle = in.read<float>();
            if (!std::isfinite(trigger.twistAngle)) throw std::runtime_error("Invalid twist angle.");
        }
        for (auto& trigger : procedural.triggers) trigger.invertHelperTwist = in.read<bool>();

        for (auto remaining = in.count(sizeof(std::uint64_t) + sizeof(float)); remaining; --remaining) {
            auto& helper = procedural.helpers.emplace_back();
            helper.bone = in.text();
            helper.influenceOutput = in.read<float>();
            if (!(helper.influenceOutput >= 0.0f)) helper.influenceOutput = 1.0f;
        }
        for (auto& trigger : procedural.triggers)
            for (auto remaining = in.count(6 * sizeof(float)); remaining; --remaining)
                trigger.additionalPoses.push_back({readVector(in), readVector(in)});
        for (auto& trigger : procedural.triggers) trigger.twistHelpers = in.read<bool>();

        procedural.smartBlend = in.read<bool>();
        procedural.twistRange = in.read<float>();
        if (!std::isfinite(procedural.twistRange)) throw std::runtime_error("Invalid twist range.");
        break;
    }
    case BoneMarkupKind::Ik: {
        auto& chain = node.value.emplace<IkSettings>();
        chain.chain = in.text();
        chain.knee = readVector(in);
        chain.center = readVector(in);
        chain.height = in.read<float>();
        chain.pad = in.read<float>();
        chain.floor = in.read<float>();
        chain.autoplayLock = in.read<bool>();
        chain.lockPosition = in.read<float>();
        chain.lockRotation = in.read<float>();
        break;
    }
    }
    return node;
}

Folder readFolder(core::BinaryReader& in)
{
    Folder folder;
    folder.uid = in.read<Uid>();
    folder.name = in.text();
    folder.enabled = in.read<bool>();
    if (!folder.uid) throw std::runtime_error("Invalid folder ID.");
    return folder;
}

enum class PhysicsRecord : std::uint32_t { Shape, Joint, Body, Pair };

PhysicsNode readPhysicsNode(core::BinaryReader& in)
{
    PhysicsNode node;
    node.uid = in.read<Uid>();
    node.name = in.text();
    node.enabled = in.read<bool>();

    switch (readEnum<PhysicsRecord>(in, std::uint32_t(PhysicsRecord::Pair))) {
    case PhysicsRecord::Shape:
        node.value = readPhysicsShape(in);
        break;
    case PhysicsRecord::Joint: {
        auto& joint = node.value.emplace<PhysicsJoint>();
        joint.bone = in.text();
        for (auto& axis : joint.axes) {
            axis.mode = readEnum<PhysicsAxisMode>(in, std::uint32_t(PhysicsAxisMode::Fixed));
            axis.min = in.read<float>();
            axis.max = in.read<float>();
            axis.friction = in.read<float>();
        }
        break;
    }
    case PhysicsRecord::Body: {
        auto& body = node.value.emplace<PhysicsBody>();
        body.bone = in.text();
        body.mergeInto = in.text();
        body.mode = readEnum<PhysicsBodyMode>(in, std::uint32_t(PhysicsBodyMode::Merge));
        body.massMode = readEnum<PhysicsMassMode>(in, std::uint32_t(PhysicsMassMode::Bias));
        body.mass = in.read<float>();
        body.massBias = in.read<float>();
        body.inertia = in.read<float>();
        body.damping = in.read<float>();
        body.rotationDamping = in.read<float>();
        body.inertiaSet = in.read<bool>();
        body.dampingSet = in.read<bool>();
        body.rotationDampingSet = in.read<bool>();
        break;
    }
    case PhysicsRecord::Pair:
        node.value = PhysicsPair{in.text(), in.text(), in.read<bool>()};
        break;
    }
    return node;
}

// A chunk holding exactly one record; extra records from a newer version are skipped.
template<class Parse>
void readSingle(core::BinaryReader& in, Parse&& parse)
{
    const auto count = in.count(8);
    if (!count) throw std::runtime_error("Empty model chunk.");

    core::parseRecord(in.text(), parse);
    for (auto i = count - 1; i; --i) in.text();
}

MaterialPath readMaterialPath(core::BinaryReader& in)
{
    MaterialPath node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid material markup id.");
    node.enabled = in.read<bool>();
    node.path = in.text();
    return node;
}

MaterialReplace readMaterialReplace(core::BinaryReader& in)
{
    MaterialReplace node;
    node.uid = in.read<Uid>();
    if (!node.uid) throw std::runtime_error("Invalid material markup id.");
    node.enabled = in.read<bool>();
    node.replacements = readReplacements(in, "Invalid material replacement.");
    return node;
}

// A row saved where its node type does not belong.
struct Mismatch : std::runtime_error
{
    Mismatch() : std::runtime_error("Mismatch node struct: a row sits where its node type does not belong.") {}
};

// Reads a count-prefixed list of records. A record that fails stops the compile: Studio writes only
// valid data, so a bad record means the file is not one it saved.
template<class Parse>
void readRecords(core::BinaryReader& in, const char* area, Parse&& parse)
{
    std::uint64_t index = 0;
    for (auto remaining = in.count(8); remaining; --remaining, ++index) {
        const auto bytes = in.text();
        try {
            core::parseRecord(bytes, parse);
        } catch (const Mismatch&) {
            throw;
        } catch (const std::exception& error) {
            throw std::runtime_error(std::string("The ") + area + " entry " + std::to_string(index + 1) +
                                     " cannot be read (" + error.what() + "). Open and save it in PulseStudio.");
        }
    }
}

std::string tagName(std::uint32_t type)
{
    std::string name;
    for (int i = 0; i < 4; ++i) name.push_back(char((type >> (8 * i)) & 255));
    return name;
}

bool known(std::uint32_t type)
{
    return type == SummaryChunk || type == DefinitionChunk || type == SourcesChunk || type == BlobChunk
        || type == OutlineChunk || type == PhysicsSettingsChunk || type == LodSettingsChunk || type == FlexNodesChunk
        || type == FlexLinksChunk || type == FlexWrinklesChunk || type == FlexVarsChunk || type == FlexSplitsChunk
        || type == AnimNodesChunk || type == AnimLinksChunk || type == PoseParamsChunk || type == InheritsChunk
        || type == ImportedSwitchesChunk;
}

template<class List>
auto* findNode(List& list, Uid uid)
{
    const auto found = std::ranges::find_if(list, [uid](const auto& node) { return node.uid == uid; });
    return found == list.end() ? nullptr : &*found;
}

// Reads the Outliner tree into the node lists. A row record is its row type, its node's record, then the rows under it.
// A folder stands in for the row it sits under: `parent` is the nearest row above that is no folder, and `on` whether
// every folder between the two is.
class OutlineReader
{
public:
    explicit OutlineReader(Document& document) : document_(document) {}

    std::vector<OutlineItem> items(core::BinaryReader& in, const std::optional<RowRef>& parent, bool on = true)
    {
        std::vector<OutlineItem> result;
        readRecords(in, "Outliner", [&](core::BinaryReader& record) {
            const auto type = readEnum<RowType>(record, kRowTypeLast);
            if (type == RowType::Folder && ownsNodes(parent)) {
                Folder folder;
                core::parseRecord(record.text(), [&](core::BinaryReader& payload) { folder = readFolder(payload); });
                claim(folder.uid);

                auto rows = items(record, parent, on && folder.enabled);
                result.insert(result.end(), std::make_move_iterator(rows.begin()), std::make_move_iterator(rows.end()));
                return;
            }

            std::optional<RowRef> row;
            core::parseRecord(record.text(), [&](core::BinaryReader& payload) { row = node(type, payload, parent, on); });

            auto children = items(record, type == RowType::Folder ? parent : row);
            if (owned(type)) {
                // A row under a child node sits where its type does not belong.
                if (!children.empty()) throw Mismatch();
                return;
            }
            result.push_back({*row, std::move(children)});
        });
        return result;
    }

private:
    static bool owned(RowType type)
    {
        return type == RowType::MeshEdit || type == RowType::MeshOperation || type == RowType::SkeletonOperation
            || type == RowType::MeshMorph || type == RowType::MeshSimplify
            || type == RowType::ModelGroupChoice || type == RowType::Hitbox || type == RowType::Trigger
            || type == RowType::HitboxRename;
    }

    // The rows under `row` are its child nodes, not nodes of its band.
    static bool ownsNodes(const std::optional<RowRef>& row)
    {
        return row && row->type != RowType::JiggleChainOptimize && row->type != RowType::BoneDefinition;
    }

    template<class List, class Node>
    RowRef push(List& list, RowType type, Node node)
    {
        const RowRef row{type, node.uid};
        if (!node.uid || !rows_.insert(row).second) throw std::runtime_error("Duplicate Outliner node ID.");

        list.push_back(std::move(node));
        return row;
    }

    // Owned child nodes join the node above them; one outside an owner of its type is a mismatch.
    template<class Owner>
    Owner& owner(std::vector<Owner>& list, const std::optional<RowRef>& parent, RowType type)
    {
        auto* found = parent && parent->type == type ? findNode(list, parent->uid) : nullptr;
        if (!found) throw Mismatch();
        return *found;
    }

    void claim(Uid uid)
    {
        if (!uid || !owned_.insert(uid).second) throw std::runtime_error("Duplicate child node ID.");
    }

    // `on` reaches the child nodes; the others follow their folders in ApplyOutline.
    RowRef node(RowType type, core::BinaryReader& in, const std::optional<RowRef>& parent, bool on)
    {
        auto& d = document_;
        switch (type) {
        case RowType::Render:
        case RowType::BoundingBox:
        case RowType::ViewBox:
        case RowType::LightingOrigin: {
            auto node = readDefinitionNode(in);
            if (std::uint32_t(node.kind) != std::uint32_t(type)) throw std::runtime_error("Invalid definition node.");
            return push(d.definitionNodes, type, std::move(node));
        }
        case RowType::Mesh: return push(d.meshes, type, readMesh(in));
        case RowType::MeshMorph: {
            auto& mesh = owner(d.meshes, parent, RowType::Mesh);
            auto node = readMeshMorph(in);
            claim(node.uid);
            node.enabled = node.enabled && on;
            mesh.edit.morphParams.push_back(std::move(node));
            return {type, mesh.edit.morphParams.back().uid};
        }
        case RowType::MeshSimplify: {
            auto& mesh = owner(d.meshes, parent, RowType::Mesh);
            auto node = readMeshSimplify(in);
            claim(node.uid);
            node.enabled = node.enabled && on;
            mesh.edit.simplifies.push_back(std::move(node));
            return {type, mesh.edit.simplifies.back().uid};
        }
        case RowType::MeshEdit: {
            auto& mesh = owner(d.meshes, parent, RowType::Mesh);
            auto block = readEditBlock(in);
            claim(block.uid);
            block.enabled = block.enabled && on;
            mesh.edit.editBlocks.push_back(std::move(block));
            return {type, mesh.edit.editBlocks.back().uid};
        }
        case RowType::MeshBandEdit: return push(d.meshEdits, type, readMeshEditNode(in));
        case RowType::MeshOperation: {
            if (!parent || (parent->type != RowType::MeshEdit && parent->type != RowType::MeshBandEdit)) throw Mismatch();
            MeshEditBlock* block = nullptr;
            if (parent->type == RowType::MeshBandEdit) {
                block = findNode(d.meshEdits, parent->uid);
            } else {
                for (auto& mesh : d.meshes)
                    if (auto* found = findNode(mesh.edit.editBlocks, parent->uid)) { block = found; break; }
            }
            if (!block || block->skeleton) throw Mismatch();
            auto op = readMeshOperationNode(in);
            claim(op.uid);
            op.enabled = op.enabled && on;
            block->operations.push_back(std::move(op));
            return {type, block->operations.back().uid};
        }
        case RowType::SkeletonOperation: {
            if (!parent || (parent->type != RowType::MeshEdit && parent->type != RowType::MeshBandEdit)) throw Mismatch();
            MeshEditBlock* block = nullptr;
            if (parent->type == RowType::MeshBandEdit) {
                block = findNode(d.meshEdits, parent->uid);
            } else {
                for (auto& mesh : d.meshes)
                    if (auto* found = findNode(mesh.edit.editBlocks, parent->uid)) { block = found; break; }
            }
            if (!block || !block->skeleton) throw Mismatch();
            auto op = readSkeletonOperationNode(in);
            claim(op.uid);
            op.enabled = op.enabled && on;
            op.ignoreSelectWarn = block->ignoreSelectWarn;
            block->skeletonOperations.push_back(std::move(op));
            return {type, block->skeletonOperations.back().uid};
        }
        case RowType::ModelGroup: return push(d.groups, type, readGroup(in));
        case RowType::ModelGroupChoice: {
            auto& group = owner(d.groups, parent, RowType::ModelGroup);
            auto choice = readGroupChoice(in);
            claim(choice.uid);
            choice.enabled = choice.enabled && on;
            group.choices.push_back(std::move(choice));
            return {type, group.choices.back().uid};
        }
        case RowType::TextureGroup: return push(d.textureGroups, type, readTextureGroup(in));
        case RowType::MaterialPath: return push(d.materials.directories, type, readMaterialPath(in));
        case RowType::MaterialReplace: return push(d.materials.replaces, type, readMaterialReplace(in));
        case RowType::BoneDefinition: return push(d.bones, type, readBoneDefinition(in));
        case RowType::Realign: return push(d.realigns, type, readRealign(in));
        case RowType::SetBindPose: return push(d.setBindPoses, type, readSetBindPose(in));
        case RowType::BoneContents: return push(d.boneContents, type, readBoneContents(in));
        case RowType::BoneFlag: return push(d.boneFlags, type, readBoneFlag(in));
        case RowType::Attachment: return push(d.attachments, type, readAttachment(in));
        case RowType::Eyeball: return push(d.eyeballs, type, readEyeball(in));
        case RowType::Eyelid: return push(d.eyelids, type, readEyelid(in));
        case RowType::SetFlex: return push(d.setFlexes, type, readSetFlex(in));
        case RowType::HitboxSet: return push(d.hitboxSets, type, readHitboxSet(in));
        case RowType::Hitbox: {
            auto& set = owner(d.hitboxSets, parent, RowType::HitboxSet);
            auto hitbox = readHitbox(in);
            claim(hitbox.uid);
            hitbox.enabled = hitbox.enabled && on;
            set.boxes.push_back(std::move(hitbox));
            return {type, set.boxes.back().uid};
        }
        case RowType::Physics: return push(d.physicsNodes, type, readPhysicsNode(in));
        case RowType::BoneMarkup: return push(d.boneMarkups, type, readBoneMarkup(in));
        case RowType::JiggleChainOptimize: return push(d.jiggleChainOptimizers, type, readJiggleChainOptimize(in));
        case RowType::Prefab: return push(d.prefabs, type, readPrefab(in));
        case RowType::HitboxRename: {
            auto& prefab = owner(d.prefabs, parent, RowType::Prefab);
            if (prefab.kind != PrefabKind::Joints) throw Mismatch();
            auto rename = readHitboxRename(in);
            claim(rename.uid);
            rename.enabled = rename.enabled && on;
            prefab.hitboxSetRenames.push_back(std::move(rename));
            return {type, prefab.hitboxSetRenames.back().uid};
        }
        case RowType::Lod: return push(d.lods, type, readLod(in));
        case RowType::Folder: return push(d.folders, type, readFolder(in));
        case RowType::Trigger: {
            auto& bone = owner(d.boneMarkups, parent, RowType::BoneMarkup);
            auto* procedural = std::get_if<ProceduralSettings>(&bone.value);
            if (!procedural || procedural->mode != ProceduralMode::Driver) throw Mismatch();

            auto trigger = readTrigger(in);
            trigger.enabled = trigger.enabled && on;
            procedural->triggers.push_back(std::move(trigger));
            return {type, 0};
        }
        case RowType::RetiredMaterialRename:
        case RowType::RetiredMaterialCollapse:
        case RowType::RetiredHierarchy: break;
        }
        throw std::runtime_error("Invalid Outliner row.");
    }

    Document& document_;
    std::set<RowRef> rows_;
    std::set<Uid> owned_;
};

Band MarkupBand(const BoneMarkupNode& node)
{
    switch (node.kind()) {
    case BoneMarkupKind::Jiggle: return Band::Jigglebones;
    case BoneMarkupKind::Procedural: return Band::ProceduralBones;
    case BoneMarkupKind::Ik: return Band::IkData;
    }
    return Band::ProceduralBones;
}

// Whether a row of this node type belongs in `band`, folders aside (Studio outline.cpp belongsIn).
bool BelongsIn(const Document& document, const RowRef& row, Band band)
{
    switch (row.type) {
    case RowType::Render:
    case RowType::BoundingBox:
    case RowType::ViewBox:
    case RowType::LightingOrigin: return band == Band::ModelDefinition;
    case RowType::Mesh: return band == Band::Meshes;
    case RowType::MeshBandEdit: {
        const auto* node = document.findMeshEdit(row.uid);
        return band == Band::Meshes || (band == Band::BoneMarkup && node && node->skeleton);
    }
    case RowType::ModelGroup: return band == Band::ModelGroups;
    case RowType::TextureGroup: return band == Band::TextureGroups;
    case RowType::MaterialPath:
    case RowType::MaterialReplace: return band == Band::MaterialMarkup;
    case RowType::BoneDefinition:
    case RowType::Realign:
    case RowType::SetBindPose: return band == Band::Skeleton;
    case RowType::BoneContents:
    case RowType::BoneFlag: return band == Band::BoneMarkup;
    case RowType::Attachment: return band == Band::Attachments;
    case RowType::Eyeball:
    case RowType::Eyelid:
    case RowType::SetFlex: return band == Band::FaceMarkup;
    case RowType::HitboxSet: return band == Band::Hitboxes;
    case RowType::Lod: return band == Band::Lods;
    case RowType::JiggleChainOptimize: return band == Band::Jigglebones;
    case RowType::Physics: {
        const auto* node = findNode(document.physicsNodes, row.uid);
        return node && band == (node->isShape() ? Band::PhysicsShapes : Band::Physics);
    }
    case RowType::BoneMarkup: {
        const auto* node = findNode(document.boneMarkups, row.uid);
        return node && band == MarkupBand(*node);
    }
    case RowType::Prefab: {
        const auto* node = findNode(document.prefabs, row.uid);
        if (!node) return false;
        return node->kind == PrefabKind::Assembly ? BandScope(band).has_value() : band == Band::Prefabs;
    }
    case RowType::Folder: return true;
    default: return false;
    }
}

// A row sitting where its node type does not belong cannot compile.
void RequireFit(const Document& document)
{
    // A folder goes anywhere, and what it holds has to fit the row it stands in for.
    const auto fits = [&](const RowRef& row, Band band, const RowRef* owner) {
        if (!owner) return BelongsIn(document, row, band);
        if (owner->type == RowType::BoneDefinition) return row.type == RowType::BoneDefinition;
        return owner->type == RowType::JiggleChainOptimize && row.type == RowType::BoneMarkup
            && BelongsIn(document, row, band);
    };
    const auto check = [&](const auto& self, const std::vector<OutlineItem>& items, Band band, const RowRef* owner) -> void {
        for (const auto& item : items) {
            const bool folder = item.row.type == RowType::Folder;
            if (!folder && !fits(item.row, band, owner)) throw Mismatch();
            self(self, item.children, band, folder ? owner : &item.row);
        }
    };
    for (std::size_t band = 0; band < kBandCount; ++band) check(check, document.outline[band], Band(band), nullptr);
}

// The nodes of one graph, each Subgraph holding its own nodes and the links between them.
void readAnimNodes(core::BinaryReader& in, Document& document, Uid graph)
{
    readRecords(in, "animation node", [&](core::BinaryReader& record) {
        AnimNode node;
        core::parseRecord(record.text(), [&](core::BinaryReader& payload) { node = readAnimNode(payload); });
        if (document.findAnimNode(node.uid)) throw std::runtime_error("Duplicate animation node ID.");

        node.graph = graph;
        const auto uid = node.uid;
        const bool subgraph = node.type == AnimNodeType::Subgraph;
        document.animNodes.push_back(std::move(node));

        if (!subgraph) {
            if (record.count(8) || record.count(8)) throw std::runtime_error("Only a Subgraph holds nodes.");
            return;
        }
        readAnimNodes(record, document, uid);
        readRecords(record, "animation link", [&](core::BinaryReader& link) { document.animLinks.push_back(readAnimLink(link)); });
    });
}

Document readDocument(core::ChunkReader& reader)
{
    Document document;
    std::map<Uid, std::string> blobs;
    const std::uint32_t version = reader.documentVersion();

    if (version < std::uint32_t(kFormatVersion))
        throw std::runtime_error("This model assembly uses an older format. Open and save it in PulseStudio.");

    bool outline = false;
    for (const auto& chunk : reader.chunks()) {
        if (chunk.type == GraphViewsChunk || chunk.type == NotesChunk || chunk.type == CompileTargetChunk ||
            chunk.type == ScriptsChunk)
            continue;
        if (!known(chunk.type)) {
            if (chunk.flags & core::ChunkRequired)
                throw std::runtime_error("This model assembly needs a newer PulseModel (section \"" +
                                         tagName(chunk.type) + "\").");
            document.unknownChunks.push_back(tagName(chunk.type));
            continue;
        }
        if (chunk.codec != 1 || chunk.schema != 1)
            throw std::runtime_error("A model section (\"" + tagName(chunk.type) + "\") uses an unsupported encoding.");

        reader.read(chunk, [&](std::istream& stream, std::uint64_t bytes) {
            core::BinaryReader in(stream, bytes);

            if (chunk.type == SummaryChunk) {
                readSingle(in, [&](core::BinaryReader& record) {
                    record.text();
                    document.game = record.text();
                });
                return;
            }
            if (chunk.type == DefinitionChunk) {
                readSingle(in, [&](core::BinaryReader& record) { document.definition = readDefinition(record); });
                in.finish();
                return;
            }
            if (chunk.type == PhysicsSettingsChunk) {
                readSingle(in, [&](core::BinaryReader& record) { document.physics = readPhysicsSettings(record); });
                in.finish();
                return;
            }
            if (chunk.type == LodSettingsChunk) {
                readSingle(in, [&](core::BinaryReader& record) { document.lodSettings = readLodSettings(record); });
                in.finish();
                return;
            }
            if (chunk.type == BlobChunk) {
                readSingle(in, [&](core::BinaryReader& record) {
                    const auto uid = record.read<Uid>();
                    blobs[uid] = record.text();
                });
                return;
            }

            if (chunk.type == OutlineChunk) {
                if (std::exchange(outline, true)) throw std::runtime_error("The model has two Outliner sections.");

                OutlineReader rows(document);
                readRecords(in, "Outliner band", [&](core::BinaryReader& record) {
                    const auto band = readEnum<Band>(record, kBandLast);
                    auto& list = document.outline[std::size_t(band)];
                    if (!list.empty()) throw std::runtime_error("A band is listed twice.");
                    list = rows.items(record, std::nullopt);
                });
            } else if (chunk.type == SourcesChunk) {
                readRecords(in, "source", [&](core::BinaryReader& record) { document.sources.push_back(readSource(record)); });
            } else if (chunk.type == InheritsChunk) {
                readRecords(in, "category inheritance", [&](core::BinaryReader& record) {
                    const auto category = readEnum<InheritCategory>(record, kInheritCategoryCount - 1);
                    CategoryInherit inherit;
                    inherit.prefab = record.read<Uid>();
                    inherit.overrides = readStrings(record);
                    document.inherits[std::size_t(category)] = std::move(inherit);
                });
            } else if (chunk.type == ImportedSwitchesChunk) {
                readRecords(in, "imported switch", [&](core::BinaryReader& record) {
                    ImportedSwitch entry;
                    entry.prefab = record.read<Uid>();
                    entry.original = record.read<Uid>();
                    entry.enabled = record.read<bool>();
                    document.importedSwitches.push_back(entry);
                });
            } else if (chunk.type == FlexNodesChunk) {
                readRecords(in, "flex node", [&](core::BinaryReader& record) { document.flexNodes.push_back(readFlexNode(record)); });
            } else if (chunk.type == FlexLinksChunk) {
                readRecords(in, "flex link", [&](core::BinaryReader& record) { document.flexLinks.push_back(readFlexLink(record)); });
            } else if (chunk.type == FlexVarsChunk) {
                readRecords(in, "local var", [&](core::BinaryReader& record) { document.flexLocalVars.push_back(record.text()); });
            } else if (chunk.type == FlexWrinklesChunk) {
                readRecords(in, "wrinkle scale", [&](core::BinaryReader& record) {
                    FlexWrinkle wrinkle;
                    wrinkle.morph = record.text();
                    wrinkle.scale = record.read<float>();
                    if (!std::isfinite(wrinkle.scale)) throw std::runtime_error("Invalid wrinkle scale.");
                    wrinkle.source = record.read<bool>();
                    document.flexWrinkles.push_back(std::move(wrinkle));
                });
            } else if (chunk.type == FlexSplitsChunk) {
                readRecords(in, "morph split", [&](core::BinaryReader& record) {
                    FlexSplit split;
                    split.morph = record.text();
                    split.factor = record.read<float>();
                    if (!std::isfinite(split.factor)) throw std::runtime_error("Invalid morph split factor.");
                    split.split = record.read<bool>();
                    document.flexSplits.push_back(std::move(split));
                });
            } else if (chunk.type == AnimNodesChunk) {
                readAnimNodes(in, document, 0);
            } else if (chunk.type == AnimLinksChunk) {
                readRecords(in, "animation link", [&](core::BinaryReader& record) { document.animLinks.push_back(readAnimLink(record)); });
            } else if (chunk.type == PoseParamsChunk) {
                readRecords(in, "pose parameter", [&](core::BinaryReader& record) {
                    auto param = readPoseParameter(record);
                    if (std::ranges::any_of(document.poseParameters, [&](const auto& other) { return other.uid == param.uid; }))
                        throw std::runtime_error("Duplicate pose parameter ID.");
                    document.poseParameters.push_back(std::move(param));
                });
            }
            in.finish();
        });
    }
    if (!outline) throw std::runtime_error("The model has no Outliner section. Open and save it in PulseStudio.");

    // Morph Split nodes of the first Flex Graph files became per-morph splits; the first node for a morph wins.
    const auto sameMorph = [](std::string_view a, std::string_view b) {
        return std::ranges::equal(a, b, [](unsigned char x, unsigned char y) { return std::tolower(x) == std::tolower(y); });
    };
    for (const auto& node : document.flexNodes) {
        if (node.type != FlexNodeType::MorphSplit || node.muted || node.name.empty()) continue;

        const bool listed = std::ranges::any_of(document.flexSplits, [&](const FlexSplit& split) { return sameMorph(split.morph, node.name); });
        if (!listed) document.flexSplits.push_back({node.name, node.values[0]});
    }
    std::erase_if(document.flexNodes, [](const FlexNode& node) { return node.type == FlexNodeType::MorphSplit; });

    for (auto& source : document.sources) {
        const auto blob = blobs.find(source.uid);
        if (blob == blobs.end())
            throw std::runtime_error("The source \"" + source.path + "\" has no embedded data. Open and save it in PulseStudio.");

        source.bytes = std::make_shared<const std::string>(std::move(blob->second));
    }

    // The stored switch of every node is its own; the folders around it then decide the effective one.
    const auto keepOwnSwitch = [](auto& nodes) {
        for (auto& node : nodes) node.userEnabled = node.enabled;
    };
    keepOwnSwitch(document.definitionNodes);
    keepOwnSwitch(document.meshes);
    keepOwnSwitch(document.meshEdits);
    keepOwnSwitch(document.groups);
    keepOwnSwitch(document.textureGroups);
    keepOwnSwitch(document.materials.directories);
    keepOwnSwitch(document.materials.replaces);
    keepOwnSwitch(document.lods);
    keepOwnSwitch(document.bones);
    keepOwnSwitch(document.realigns);
    keepOwnSwitch(document.setBindPoses);
    keepOwnSwitch(document.boneContents);
    keepOwnSwitch(document.boneFlags);
    keepOwnSwitch(document.attachments);
    keepOwnSwitch(document.eyeballs);
    keepOwnSwitch(document.eyelids);
    keepOwnSwitch(document.setFlexes);
    keepOwnSwitch(document.hitboxSets);
    keepOwnSwitch(document.physicsNodes);
    keepOwnSwitch(document.boneMarkups);
    keepOwnSwitch(document.jiggleChainOptimizers);
    keepOwnSwitch(document.prefabs);
    RequireFit(document);
    ApplyOutline(document);
    return document;
}

} // namespace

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
    Reorder(document.realigns, order, RowType::Realign);
    Reorder(document.setBindPoses, order, RowType::SetBindPose);
    Reorder(document.boneContents, order, RowType::BoneContents);
    Reorder(document.boneFlags, order, RowType::BoneFlag);
    Reorder(document.attachments, order, RowType::Attachment);
    Reorder(document.eyeballs, order, RowType::Eyeball);
    Reorder(document.eyelids, order, RowType::Eyelid);
    Reorder(document.setFlexes, order, RowType::SetFlex);
    Reorder(document.hitboxSets, order, RowType::HitboxSet);
    Reorder(document.physicsNodes, order, RowType::Physics);
    Reorder(document.boneMarkups, order, RowType::BoneMarkup);
    Reorder(document.jiggleChainOptimizers, order, RowType::JiggleChainOptimize);
    Reorder(document.prefabs, order, RowType::Prefab);
    Reorder(document.lods, order, RowType::Lod);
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
    follow(document.bones, RowType::BoneDefinition);
    follow(document.realigns, RowType::Realign);
    follow(document.setBindPoses, RowType::SetBindPose);
    follow(document.boneContents, RowType::BoneContents);
    follow(document.boneFlags, RowType::BoneFlag);
    follow(document.attachments, RowType::Attachment);
    follow(document.eyeballs, RowType::Eyeball);
    follow(document.eyelids, RowType::Eyelid);
    follow(document.setFlexes, RowType::SetFlex);
    follow(document.hitboxSets, RowType::HitboxSet);
    follow(document.physicsNodes, RowType::Physics);
    follow(document.boneMarkups, RowType::BoneMarkup);
    follow(document.jiggleChainOptimizers, RowType::JiggleChainOptimize);
    follow(document.prefabs, RowType::Prefab);

    for (auto& optimizer : document.jiggleChainOptimizers) optimizer.members.clear();
    for (const auto& markup : document.boneMarkups) {
        const auto* place = placeOf(RowType::BoneMarkup, markup.uid);
        if (!place || !place->optimizer) continue;

        const auto optimizer = std::ranges::find(document.jiggleChainOptimizers, place->optimizer, &JiggleChainOptimize::uid);
        if (optimizer != document.jiggleChainOptimizers.end()) optimizer->members.push_back(markup.uid);
    }

    for (auto& bone : document.bones) {
        const auto* place = placeOf(RowType::BoneDefinition, bone.uid);
        const bool nested = place && place->owner && place->owner->type == RowType::BoneDefinition;
        bone.owner = nested ? place->owner->uid : 0;
    }
    for (auto& node : document.meshEdits)
        if (const auto* place = placeOf(RowType::MeshBandEdit, node.uid)) node.boneMarkup = place->band == Band::BoneMarkup;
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

Document LoadDocument(const std::string& path)
{
    core::ChunkReader reader(path);
    return readDocument(reader);
}

} // namespace pulse::mdlasm
