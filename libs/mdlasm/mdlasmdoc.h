// mdlasmdoc.h - the decoded contents of an .mdlasm model assembly.
//
// Mirrors what the Model Assembler saves (Studio modeleditor/document.h). Only compiler-facing
// fields are kept; editor-only values are read and dropped. Values are in the space the .qc commands
// read them in, except where a field says otherwise.

#ifndef PULSEMODEL_MDLASMDOC_H
#define PULSEMODEL_MDLASMDOC_H

#include <algorithm>
#include <array>
#include <compare>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "math/math.h"
#include "pulselimits.h"
#include "settings/compilesettings.h"
#include "settings/meshsettings.h"

namespace pulse::mdlasm {

namespace limits = pulse::limits;

// The only format read; Studio converts older files when it opens them and mirrors this as CompilerOldestFormat
// (assembly.cpp).
inline constexpr int kFormatVersion = 38;

using Uid = std::uint64_t;

struct MeshOperationNode : source::EditMeshOperation
{
    std::uint64_t uid = 0;
    bool enabled = true;
};

struct SkeletonOperationNode : source::EditSkeletonOperation
{
    std::uint64_t uid = 0;
    bool enabled = true;
};

// One edit block of a $rendermesh: a Mesh Stack Operation or, with `skeleton`, a Skeleton Stack Operation.
struct MeshEditBlock
{
    std::uint64_t uid = 0;
    bool enabled = true;
    bool ignoreSelectWarn = false;
    bool skeleton = false;
    bool startNoneSelection = false;
    std::vector<MeshOperationNode> operations;
    std::vector<SkeletonOperationNode> skeletonOperations;
    std::string editorName;

    std::size_t size() const { return skeleton ? skeletonOperations.size() : operations.size(); }
};

struct MeshMorphNode
{
    std::uint64_t uid = 0;
    bool enabled = true;
    bool skipMorphs = false;
    bool ignoreMorphNormals = false;
    bool generateStereoSplit = false;
    float stereoSplitRatio = 0.9f;
};

struct MeshSimplifyNode
{
    std::uint64_t uid = 0;
    bool enabled = true;
    bool skeletalAware = false;
    std::vector<std::pair<float, int>> decimates; // (factor, face tag or -1 = all)
    std::vector<source::MeshFilter::TagEntry> tags;
};

// The options of one $rendermesh body, in script order.
struct RenderMeshEdit
{
    std::string name;
    source::MeshFilter filter;
    std::vector<MeshEditBlock> editBlocks;
    std::vector<MeshMorphNode> morphParams;
    std::vector<MeshSimplifyNode> simplifies;
    bool noMorph = false;
    bool ignoreMorphNormals = false; // morphs move vertices, the mesh keeps its own normals
    bool skeletalAwareDecimation = false;
    std::vector<std::pair<float, int>> decimates; // (factor, face tag or -1 = all)

    bool effectiveNoMorph() const
    {
        for (const auto& node : morphParams)
            if (node.enabled) return node.skipMorphs;
        return false;
    }

    bool effectiveIgnoreMorphNormals() const
    {
        for (const auto& node : morphParams)
            if (node.enabled) return node.ignoreMorphNormals;
        return false;
    }

    bool effectiveGenerateStereoSplit() const
    {
        for (const auto& node : morphParams)
            if (node.enabled) return node.generateStereoSplit;
        return false;
    }

    float effectiveStereoSplitRatio() const
    {
        for (const auto& node : morphParams)
            if (node.enabled) return node.stereoSplitRatio;
        return 0.9f;
    }
};

enum class SourceKind : std::uint32_t { Mesh, Animation, Physics, FlexRig, Joints };

// A source file embedded in the document. `path` and `modified` drive the automatic refresh from the original file.
struct SourceFile
{
    Uid uid = 0;
    SourceKind kind = SourceKind::Mesh;
    std::string path; // UTF-8 path of the original
    std::int64_t modified = 0; // file time ticks of the original
    std::shared_ptr<const std::string> bytes; // immutable, shared between document snapshots
};

// Auto follows the DMX up axis (rotationSet false in the compiler). Angles is `$transformmodel angles`
// and the rest are `$upaxis`; z and -z are the same rotation, so only one exists (qcsettings.cpp CmdUpAxis).
enum class RotationMode : std::uint32_t { Auto, Angles, UpX, UpNegX, UpY, UpNegY, UpZ };

enum class ModelRenderPass : std::uint32_t { None, Opaque, MostlyOpaque };

struct RenderDefinition
{
    ModelRenderPass pass = ModelRenderPass::None;
    bool ambientBoost = false;
    bool doNotCastShadows = false;
    bool castTextureShadows = false;
    bool constantDirectionalLight = false;
    float directionalLightScale = 0.0f;
    bool noForcedFade = false;
};

enum class DefinitionNode : std::uint8_t { Render, BoundingBox, ViewBox, LightingOrigin };
inline constexpr std::uint8_t kDefinitionNodeLast = std::uint8_t(DefinitionNode::LightingOrigin);

// A child node of Model Definition: the Render Definition, `$bbox`, `$cbox` or `$illumposition`. Each is opt-in (none
// lets the compiler derive the box or position). The first enabled node of a kind is the one compiled.
struct DefinitionNodeEntry
{
    Uid uid = 0;
    DefinitionNode kind = DefinitionNode::Render;
    std::string name;
    bool enabled = true;
    RenderDefinition render;
    // Bounding Box and View Box: minimum and maximum.
    math::Vector3 box[2];
    // Lighting Origin: the position, in the space of `illumBone` when set; empty = static position.
    math::Vector3 illum;
    std::string illumBone;
    bool userEnabled = true;
};

// ModelDefinition: model-wide values.
struct ModelDefinition
{
    std::string name;        // $modelname
    std::string surfaceProp; // $surfaceprop
    std::int32_t contents = 1; // $contents flag word, CONTENTS_SOLID by default

    float scale = 1.0f;             // $scale
    math::Vector3 origin;           // $origin, source axes
    RotationMode rotationMode = RotationMode::Auto;
    math::Vector3 angles;           // degrees (pitch, yaw, roll), used by Angles
    compile::Archetype archetype = compile::Archetype::General;

    // Face Markup band settings; at their defaults they compile the same as no eye data.
    math::Vector3 eyePosition;      // scaled by $scale
    bool eyeAutoHeight = false;
    float eyeMaxDeflection = 30;    // $maxeyedeflection in degrees; 30 is the engine's own default
    bool forcePhonemeCrossfade = false; // $forcephonemecrossfade
    int weightFitPoses = limits::kWeightFitPoses;
    compile::BoneCullType boneCullMethod = compile::BoneCullType::Aggressive;
    std::string rootBone;           // $root; empty = bone 0
};

// One `$rendermesh`: the embedded source it reads and its edit options.
struct MeshEntry
{
    Uid uid = 0;
    Uid source = 0;
    bool enabled = true; // a disabled mesh is kept but not built
    RenderMeshEdit edit;
    bool userEnabled = true;
    float importScale = 1; // scales the source before $scale
    // Moves the scaled source, its skeleton and its morphs, in the file's axes and before $scale.
    math::Vector3 importOrigin, importAngles; // degrees, pitch yaw roll
};

// The categories an edit sits in when it is not under one mesh.
enum class EditBand : std::uint32_t { Meshes, BoneMarkup, Skeleton };

// A Mesh Edit or Skeleton Edit in a category instead of under one mesh. In the Meshes band it edits every mesh listed
// before it in MeshOrder, after that mesh's own blocks.
struct MeshEditNode : MeshEditBlock
{
    bool userEnabled = true;
    // Follows the band the node sits in (ApplyOutline).
    EditBand band = EditBand::Meshes;

    // A Skeleton Edit in Bone Markup or Skeleton runs on every source of the compile after the Meshes edits.
    bool onEverySource() const { return band != EditBand::Meshes; }
};

// One choice of a body group: the render meshes it draws (fused when several), or blank when none. An empty
// name lets the compiler name the choice after its meshes.
struct ModelGroupChoice
{
    Uid uid = 0;
    bool enabled = true;
    std::vector<Uid> meshes;
    std::string name;
};

// A `$modelgroup`: one body part with its choices.
struct ModelGroup
{
    Uid uid = 0;
    std::string name;
    bool enabled = true; // a disabled group is kept but not built
    std::vector<ModelGroupChoice> choices;
    bool userEnabled = true;
};

struct MaterialRule
{
    std::string from, to;

    bool complete() const { return !from.empty() && !to.empty(); }
};

// One skin: skin 0 is the model's own materials and each enabled Texture Group node, in document order, adds the
// next skin. It lists the materials it replaces, each named without its folders. The name is editor-only.
struct TextureGroup
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
    std::vector<MaterialRule> replacements;
    bool userEnabled = true;
};

// Material Markup nodes; a disabled node is kept in the file but not compiled.
struct MaterialPath
{
    Uid uid = 0;
    bool enabled = true;
    std::string path;
    bool userEnabled = true;
};

// Replace Material: after every source has loaded, the enabled nodes run in document order, each on the materials
// the nodes before it left. A rule names a material without its folders and its replacement as a path under
// materials/; the texture keeps its path flag.
struct MaterialReplace
{
    Uid uid = 0;
    bool enabled = true;
    std::vector<MaterialRule> replacements;
    bool userEnabled = true;
};

struct MaterialMarkup
{
    std::vector<MaterialPath> directories;
    std::vector<MaterialReplace> replaces;
};

// One `$definebone`. A nested definition (`owner`) takes the bone around it as its parent.
struct BoneDefinition
{
    struct Bind
    {
        std::string parent;
        math::Vector3 origin, angles;
        bool unlocked = false;
    } bind;

    Uid uid = 0;
    std::string bone, legacyName;
    bool enabled = true;
    Uid owner = 0;
    // False for a definition Studio has no pose for; it cannot compile.
    bool poseSet = true;
    bool userEnabled = true;

    bool targetsBone() const { return enabled && !bone.empty(); }
};

enum class BindPoseMode : std::uint32_t { Animation, Pose };

// A hand-posed bone: its world transform in source space, the position without `$scale` and the angles as
// (pitch, yaw, roll) degrees.
struct BindPoseBone
{
    std::string bone;
    math::Vector3 position, angles;
};

// One `$setbindpose`: a frame of an embedded animation, or bones posed by hand.
struct SetBindPoseNode
{
    Uid uid = 0;
    BindPoseMode mode = BindPoseMode::Animation;
    Uid source = 0;
    std::string clip;
    int frame = 0;
    bool meshOnly = false;
    std::vector<BindPoseBone> bones;
    bool enabled = true;
    bool userEnabled = true;
};

// A Jigglebone Chain Optimize node: the jigglebones and Jigglebone Chains under it in the Outliner (`members`, from the
// tree) have each chain of them compiled with `outputBones` bones. `mergeBranches` joins a chain that forks first.
struct JiggleChainOptimize
{
    Uid uid = 0;
    int outputBones = 3;
    bool mergeBranches = false;
    bool enabled = true;
    bool userEnabled = true;
    std::vector<Uid> members;
};

// A point of a curve over a Jigglebone Chain (compile.h FalloffPoint).
struct FalloffPoint
{
    float place = 0, value = 0;
    bool corner = false;
};

// A Jigglebone Chain node: the bones it starts at and those below them become jigglebones that share these settings
// (compile.h SoftChain). The limits are in degrees, the shape is a compile.h FalloffShape value.
struct SoftChainNode
{
    Uid uid = 0;
    std::string root;
    bool multiple = false; // starts at `moreRoots` too
    std::vector<std::string> moreRoots;
    bool enabled = true;
    bool userEnabled = true;
    bool rootMoves = true;
    bool align = false;
    float pull = 0, spring = 0, stiffness = 0, gravity = 0;
    bool limitsAngle = false, limitsYaw = false, limitsPitch = false;
    float angleLimit = 0;
    float minYaw = 0, maxYaw = 0, minPitch = 0, maxPitch = 0;
    std::vector<FalloffPoint> limitCurve;
    float massCenter = 0, massRootWidth = 0, massTipWidth = 0, massAmount = 1, massShape = 0;

    // The bones the chain starts at, without the unset ones.
    std::vector<std::string> roots() const;
    // The bone that names the chain; empty when it has none.
    std::string firstRoot() const;
};

enum class BoneFlag : std::uint32_t { BoneMerge, AlwaysCollapse };

// One `$bonemerge` or `$alwayscollapse` on `bone`.
struct BoneFlagNode
{
    Uid uid = 0;
    std::string bone;
    BoneFlag kind = BoneFlag::BoneMerge;
    bool enabled = true;
    bool userEnabled = true;

    bool targetsBone() const { return enabled && !bone.empty(); }
};

// One `$jointcontents`: the flag word of `bone` and the children without their own. A later node on the
// same bone replaces it.
struct BoneContentsNode
{
    Uid uid = 0;
    std::string bone;
    std::int32_t contents = 1;
    bool enabled = true;
    bool userEnabled = true;

    bool targetsBone() const { return enabled && !bone.empty(); }
};

struct Attachment
{
    Uid uid = 0;
    std::string name, bone;
    math::Vector3 origin, angles;
    bool enabled = true;
    bool absolute = false, rigid = false, worldAlign = false, anglesSet = false;
    bool declare = false; // a Declare Attachment: `$declareattachment` of `name`, no point of its own
    bool userEnabled = true;
};

// One `eyeball`. The origin is in source axes, scaled by `$scale`; with `center` it is an offset in final axes
// from the bounding box center of the vertices wearing the material.
// One pose of an eyelid: the morph that shapes the lid there and the height on the eye, in source units, where it
// applies.
// One `$setflex`: a fixed amount of a morph baked into the rest mesh.
struct SetFlexNode
{
    Uid uid = 0;
    std::string morph;
    float strength = 1;
    bool enabled = true;
    bool userEnabled = true;
};

// A whole copy of `morph` named `name`, made before $setflex, wrinkle scales and stereo splits.
struct CloneMorphNode
{
    Uid uid = 0;
    std::string name, morph;
    bool enabled = true;
    bool userEnabled = true;
};

// Whether the legs' own scale multiplies the model's or replaces it.
enum class LegsScaleMode : std::uint32_t { Scaled, Overwrite };

// A second model: this one without the skin of the bones below `chest`, hitboxes, physics, eyes, morphs and lower LODs.
// A shoulder is a bone below the chest that keeps its own skin, as jigglebones on it or the chest do; a cull bone
// goes with everything below it, wherever it is. What is above `spine`, up to the chest, is held still.
struct FirstPersonLegsNode
{
    Uid uid = 0;
    std::string model; // as $modelname
    std::string chest;
    std::vector<std::string> shoulders, culls;
    bool ownScale = false; // `scale` is read only with it
    LegsScaleMode scaleMode = LegsScaleMode::Scaled;
    float scale = 1.0f;
    std::string spine;
    bool crouchPoses = true; // read only with `spine`
    bool enabled = true;
    bool userEnabled = true;
};

struct EyelidPose
{
    std::string morph;
    float height = 0;
};

struct Eyeball
{
    Uid uid = 0;
    std::string name, bone, material;
    math::Vector3 origin;
    bool center = false;
    float diameter = 1, angle = 0, pupilScale = 1;
    bool enabled = true;
    bool userEnabled = true;
};

enum class EyelidType : std::uint32_t { Upper, Lower };

// One lid of the face, as `$eyelid` authors it. The lid follows the aimed eye by its height: the lowerer, neutral and
// raiser poses (in that order) blend as that height crosses their own. It binds to eyeballs by name: with both set it
// is a stereo lid whose right and left sides each get their own descs; with one set, a lid for that eye alone.
// `split` keeps only the vertices of each morph on one side of the midline, so one morph can serve both eyes; 0 uses
// the whole morph.
struct EyelidNode
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
    EyelidType type = EyelidType::Upper;
    std::string rightEye, leftEye;
    std::array<EyelidPose, 3> poses;
    float split = 0;
    bool userEnabled = true;

    bool authored() const
    {
        return std::ranges::any_of(poses, [](const EyelidPose& pose) { return !pose.morph.empty(); });
    }
};

struct Hitbox
{
    Uid uid = 0;
    std::string name, bone;
    math::Vector3 min{-4, -4, -4}, max{4, 4, 4}, angles;
    float radius = 2;
    int group = 0;
    bool enabled = true, capsule = false;
};

struct HitboxSet
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
    std::vector<Hitbox> boxes;
    bool userEnabled = true;
};

enum class PhysicsShapeType : std::uint32_t { Box, Sphere, Capsule, FromFile, FromRenderMesh, FromRender };
enum class PhysicsAxisMode : std::uint32_t { Unset, Free, Limit, Fixed };
enum class PhysicsBodyMode : std::uint32_t { Default, Skip, Merge };
enum class PhysicsMassMode : std::uint32_t { Default, Fixed, Bias };

struct PhysicsShape
{
    PhysicsShapeType type = PhysicsShapeType::Box;
    std::string bone;
    math::Vector3 min{-4, -4, -4}, max{4, 4, 4}, angles, center;
    float radius = 2, endRadius = 2;
    int segments = 6;
    bool merge = true;

    Uid source = 0;
    std::string renderMesh;
    math::Vector3 offsetOrigin, offsetAngles;
    float importScale = 1;
    compile::PhysicsImportType importType = compile::PhysicsImportType::Skinned;
    int maxConvex = limits::kMaxConvexPieces;
    bool concave = false, remove2d = false;
    float decimationFactor = 0.22f, concavity = 0.04f, cullWeight = 0.42f;
    int maxHulls = 0, maxDepth = 4;
    std::vector<std::string> extraBones, excludedMeshes;
};

struct PhysicsAxis
{
    PhysicsAxisMode mode = PhysicsAxisMode::Unset;
    float min = 0, max = 0, friction = 1;
};

struct PhysicsJoint
{
    std::string bone;
    std::array<PhysicsAxis, 3> axes;
};

struct PhysicsBody
{
    std::string bone, mergeInto;
    PhysicsBodyMode mode = PhysicsBodyMode::Default;
    PhysicsMassMode massMode = PhysicsMassMode::Default;
    float mass = 1, massBias = 1, inertia = 1, damping = 0, rotationDamping = 0;
    bool inertiaSet = false, dampingSet = false, rotationDampingSet = false;
};

struct PhysicsPair
{
    std::string first, second;
    bool collide = true;
};

// A shape of the Physics Shape category, or a joint, body override or collision pair of Physics Definition. They share
// one list.
struct PhysicsNode
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
    std::variant<PhysicsShape, PhysicsJoint, PhysicsBody, PhysicsPair> value;
    bool userEnabled = true;

    bool isShape() const { return std::holds_alternative<PhysicsShape>(value); }
};

struct PhysicsSettings
{
    std::string rootBone, fileName;
    math::Vector3 massCenter;
    float mass = 1, damping = 0, rotationDamping = 0, inertia = 1, drag = -1;
    float weldPosition = 0, weldNormal = 0.999f;
    bool autoMass = false, massCenterSet = false, noSelfCollisions = false, assumeWorldSpace = false;
    bool animatedFriction = false;
    int frictionMin = 0, frictionMax = 0;
    float frictionIn = 0, frictionOut = 0, frictionHold = 0;
};

enum class BoneMarkupKind : std::uint32_t { Jiggle, Procedural, Ik };

// `$jigglebone`: Flexibility picks is_flexible or is_rigid, Base picks has_base_spring or is_boing; the two
// choices are independent and each can be None. Defaults are the compiler's (JiggleBone in compile.h).
enum class JiggleStyle : std::uint32_t { Flexible, Rigid, None };
enum class JiggleBase : std::uint32_t { None, BaseSpring, Boing };
// The bone axis that points at the tip, in the order of compile.h TipAxis. The compile turns it onto +Z.
enum class JiggleTipAxis : std::uint32_t { PosX, PosY, PosZ, NegX, NegY, NegZ };

struct JiggleSettings
{
    JiggleStyle style = JiggleStyle::Flexible;
    JiggleBase base = JiggleBase::None;
    JiggleTipAxis tipAxis = JiggleTipAxis::PosZ;
    // `allow_length_flex` of is_flexible; the along spring only applies while it is on.
    bool lengthFlex = false;

    float length = 10, tipMass = 0;
    float yawStiffness = 100, yawDamping = 0, pitchStiffness = 100, pitchDamping = 0;
    float alongStiffness = 100, alongDamping = 0;
    float yawFriction = 0, yawBounce = 0, pitchFriction = 0, pitchBounce = 0;
    bool angleConstraint = false, yawConstraint = false, pitchConstraint = false;
    float angleLimit = 0, minYaw = 0, maxYaw = 0, minPitch = 0, maxPitch = 0;

    // A direction without its constraint keeps the compiler's -100 to 100 range and no friction.
    float baseMass = 0, baseStiffness = 100, baseDamping = 0;
    bool baseLeftConstraint = false, baseUpConstraint = false, baseForwardConstraint = false;
    float baseMinLeft = -100, baseMaxLeft = 100, baseLeftFriction = 0;
    float baseMinUp = -100, baseMaxUp = 100, baseUpFriction = 0;
    float baseMinForward = -100, baseMaxForward = 100, baseForwardFriction = 0;

    // Degrees. 45 stands for the compiler's literal 0.7071 cosine; any other angle is stored as its cosine.
    float boingImpactSpeed = 100, boingImpactAngle = 45, boingDampingRate = 0.25f;
    float boingFrequency = 30, boingAmplitude = 0.35f;
};


// Twist compiles three triggers: the pose, then the driver turned by +twistAngle and -twistAngle degrees about its
// own twistAxis, each with the helper pose turned the same way about the helper's own helperTwistAxis, or the
// opposite way with invertHelperTwist. Without twistHelpers the helpers keep their pose in all three.
enum class TriggerKind : std::uint32_t { Pose, Twist };
enum class TwistAxis : std::uint32_t { X, Y, Z };

struct HelperPose
{
    math::Vector3 angles, position;
};

// One `trigger` line of `$driverbone`: rotations are RadianEuler degrees (x roll, y pitch, z yaw), the
// helper position is in model units.
struct ProceduralTrigger
{
    bool enabled = true;
    float tolerance = 90;
    math::Vector3 driverAngles, helperAngles, helperPosition;
    TriggerKind kind = TriggerKind::Pose;
    TwistAxis twistAxis = TwistAxis::X, helperTwistAxis = TwistAxis::X;
    float twistAngle = 100;
    bool invertHelperTwist = false;
    bool twistHelpers = true;
    // The pose of each additional bone, in the order of ProceduralSettings::helpers. A bone past the end takes
    // the trigger's own helper pose.
    std::vector<HelperPose> additionalPoses;

    // `helper` -1 is the entry's own bone.
    HelperPose helperPose(int helper = -1) const
    {
        if (helper >= 0 && std::size_t(helper) < additionalPoses.size()) return additionalPoses[std::size_t(helper)];
        return {helperAngles, helperPosition};
    }
};

// Driver: `$driverbone`, the node's bone is the helper. AimAt: `$driveraimat`.
enum class ProceduralMode : std::uint32_t { Driver, AimAt };

// A further helper of a Driver entry. It compiles to its own `$driverbone` with the entry's driver, triggers and
// influence in, and its own influence out. An empty bone is skipped.
struct ProceduralHelper
{
    std::string bone;
    float influenceOutput = 1.0f;
};

struct ProceduralSettings
{
    ProceduralMode mode = ProceduralMode::Driver;
    std::string driver;
    bool local = false;
    math::Vector3 basePosition;
    // Scale the driver's rotation and the helper's pose from their bind poses. Input above 0, output 0 or more.
    float influenceInput = 1.0f, influenceOutput = 1.0f;
    // The triggers become target poses the compiler fits its own triggers to; their tolerance and twist are not read.
    // The driver may twist up to twistRange degrees either way without changing the pose.
    bool smartBlend = false;
    float twistRange = 40;
    std::vector<ProceduralTrigger> triggers;
    std::vector<ProceduralHelper> helpers;

    std::string target;
    math::Vector3 up{0, 0, 1}, aim{1, 0, 0};
};

// `$ikchain` with the optional `$ikautoplaylock` of the same chain. The node's bone is the chain's end bone;
// its two parents complete the three links.
struct IkSettings
{
    std::string chain;
    math::Vector3 knee, center;
    float height = 18, pad = 0, floor = 0;
    bool autoplayLock = false;
    float lockPosition = 1, lockRotation = 0.1f;
};

// An entry of the Jigglebones, Procedural Bones or IK Data category, by its kind. They share one list, and no bone has
// two entries across the three.
struct BoneMarkupNode
{
    Uid uid = 0;
    std::string bone;
    bool enabled = true;
    std::variant<JiggleSettings, ProceduralSettings, IkSettings> value;
    bool userEnabled = true;

    BoneMarkupKind kind() const { return BoneMarkupKind(value.index()); }
    bool targetsBone() const { return enabled && !bone.empty(); }
};

// A Prefabs entry: a DMX whose rig is read in place of authoring it. Joints is `$datamodeljoints` (the four toggles
// pick what it imports; all off imports nothing), Physics is `$datamodelphysics`. Both follow their file.
// Assembly imports the nodes of another .mdlasm or .mdlasm_prefab (mdlasmprefab.h).
enum class PrefabKind : std::uint32_t { Joints, Physics, Assembly };

// The Outliner category an Assembly prefab sits in, which is what it imports; All is the Prefabs band.
enum class PrefabScope : std::uint32_t
{
    All, Meshes, ModelGroups, MaterialMarkup, Lods, Skeleton, ProceduralBones, Attachments, Eyeballs, Hitboxes, Physics,
    TextureGroups, Jigglebones, IkData, BoneMarkup, PhysicsShapes, GameData
};
inline constexpr std::uint32_t kPrefabScopeLast = std::uint32_t(PrefabScope::GameData);

// The category an entry is listed in.
inline PrefabScope MarkupScope(const BoneMarkupNode& node)
{
    switch (node.kind()) {
    case BoneMarkupKind::Jiggle: return PrefabScope::Jigglebones;
    case BoneMarkupKind::Procedural: return PrefabScope::ProceduralBones;
    case BoneMarkupKind::Ik: return PrefabScope::IkData;
    }
    return PrefabScope::ProceduralBones;
}

// Where a Prefabs-band Assembly entry's nodes go in every category: after the model's own nodes or before them.
enum class PrefabImportType : std::uint32_t { Last, First };

// $renamehboxset on a Joints entry: a hitbox set of its file imported under another name.
struct HitboxSetRename
{
    Uid uid = 0;
    bool enabled = true;
    std::string from, to;
    bool complete() const { return !from.empty() && !to.empty(); }
};

struct PrefabNode
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
    PrefabKind kind = PrefabKind::Joints;
    Uid source = 0;
    bool jigglebones = true, proceduralbones = true, hitboxes = true, attachments = true;
    std::vector<HitboxSetRename> hitboxSetRenames;
    // Assembly only: the file, relative to the folder of the file holding this node, with forward slashes.
    std::string path;
    // Assembly only: the category it imports, which is the band it sits in (ApplyOutline).
    PrefabScope scope = PrefabScope::All;
    bool userEnabled = true;
    // Prefabs-band Assembly entries only.
    PrefabImportType importType = PrefabImportType::Last;

    bool imports() const { return enabled && (kind == PrefabKind::Assembly ? !path.empty() : source != 0); }
};


// A Remove Components entry: a material (by name) or a mesh (a render mesh, its source file or a fused choice).
enum class LodComponentKind : std::uint32_t { Material, Mesh };

struct LodComponent
{
    LodComponentKind kind = LodComponentKind::Material;
    std::string name;
};

// One LOD after the implicit root LOD: every model without the removed components, simplified as a whole with
// `simplify`.
struct LodNode
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
    bool shadow = false;
    float switchValue = 0.0f;
    bool facial = true;
    bool shadowMaterials = false; // use_shadowlod_materials, shadow LOD only

    source::SimplifySettings simplify;
    bool visualizeEdges = false; // Studio preview only
    std::vector<LodComponent> removeComponents;
    bool userEnabled = true;
};

// `$minlod` and `$allowrootlods`.
struct LodSettings
{
    int minLod = 0;
    int allowRootLods = 0;
};

// The Flex Graph: nodes and links of one graph for the whole model. Controller, Constant and the inputs' own
// values are numbers; names and the morph choice sit in `name`. flexgraph.h says which fields a type reads.
enum class FlexNodeType : std::uint32_t
{
    Controller, Constant, MorphValue, LocalVarGet,
    Add, Subtract, Multiply, Divide, Negate, Min, Max,
    Clamp, Invert, MapRange, Mix, Abs,
    FlexOutput, LocalVar,
    Reroute, Frame,
    // Added after the first release of the graph: later values keep older documents readable. Math is Add, Subtract,
    // Multiply, Divide, Minimum or Maximum by `mode`; the six single-operation types above remain loadable.
    Math, Crossfade,
    // Retired node of the first Flex Graph files; loading turns each into a FlexSplit and drops the node.
    MorphSplit,
    // Rig nodes: what the game's flex ops do (combo, dominate, 2-way, n-way, eyelid), written as the rule math they equal.
    Combination, Dominate, TwoWay, NWay, Eyelid,
    // Brings the flex graph of the assembly file `name` names; merged before the graph compiles (mdlasmprefab.h).
    Prefab,
    // Wire portals: a Receive reads what the Send with the same label `name` is given, with no link between them.
    PortalSend, PortalReceive
};

inline constexpr std::size_t FlexNodeValues = 5;

struct FlexNode
{
    Uid uid = 0;
    FlexNodeType type = FlexNodeType::Constant;
    float x = 0, y = 0;
    bool muted = false, collapsed = false;
    // The enclosing Frame node, 0 when loose.
    Uid parent = 0;
    // Controller, Local Var and Local Var Get: the variable. Flex Output and Morph Value: the morph. Frame, Send and Receive: a label.
    std::string name;
    // Controller only: its `$flexcontroller` group.
    std::string group;
    float min = 0.0f, max = 1.0f;
    // Controller only: a left and a right controller, so the morphs it feeds become L/R pairs.
    bool stereo = false;
    // Math: which operation.
    int mode = 0;
    // What each input socket reads while it has no link; Constant keeps its number in [0].
    std::array<float, FlexNodeValues> values{};
    // Frame only: its size while it holds no node.
    float width = 240.0f, height = 160.0f;
};

struct FlexLink
{
    Uid from = 0, to = 0;
    int fromSocket = 0, toSocket = 0;
};

// `$wrinklescale <morph> <scale>`: how much of a morph's movement also drives the wrinkle map; 0 writes none.
struct FlexWrinkle
{
    std::string morph;
    float scale = 0.0f;
    bool source = false;   // keeps the source's own wrinkle over a prefab's scale; writes nothing
    bool imported = false; // came with a prefab's meshes; not reported when no mesh has the morph
};

// `$morphsplitstereo <morph> <factor>`: the morph is listed as `<name>L` and `<name>R`. The mesh's own balance is
// kept when it has any, else one is generated across the midline with the factor (0 generates none).
struct FlexSplit
{
    std::string morph;
    float factor = 0.0f;
    bool split = true;     // false keeps the morph joined over a prefab's split; writes nothing
    bool imported = false; // came with a prefab's meshes; not reported when no mesh has the morph
    bool source = true;    // true uses the mesh balance from the source file or Morph Params
};


// An Outliner folder. It holds rows of any category and never decides one: a node's category is the band it sits in.
// One inside a node that owns child nodes, such as a mesh, is not kept: reading it gives its switch to the nodes in it.
struct Folder
{
    Uid uid = 0;
    std::string name;
    bool enabled = true;
};

// The Outliner's categories, as Studio stores them (document.h Band).
enum class Band : std::uint32_t
{
    ModelDefinition, Meshes, ModelGroups, TextureGroups, MaterialMarkup, Lods, Skeleton, BoneMarkup, ProceduralBones,
    Jigglebones, IkData, Attachments, FaceMarkup, Hitboxes, PhysicsShapes, Physics, Prefabs, GameData
};
inline constexpr std::uint32_t kBandLast = std::uint32_t(Band::GameData);
inline constexpr std::size_t kBandCount = kBandLast + 1;

// An Outliner row type, as Studio stores it (document.h RowType).
enum class RowType : std::uint32_t
{
    Render, BoundingBox, ViewBox, LightingOrigin, Mesh, MeshEdit, MeshBandEdit, ModelGroup, TextureGroup, MaterialPath,
    RetiredMaterialRename, RetiredMaterialCollapse, BoneDefinition, RetiredRealign, RetiredHierarchy, BoneContents,
    Attachment, Eyeball, Eyelid, HitboxSet, Hitbox, Physics, BoneMarkup, Trigger, HitboxRename, Prefab, Lod, Folder,
    BoneFlag, SetFlex, SetBindPose, JiggleChainOptimize, MeshOperation, SkeletonOperation, ModelGroupChoice, MeshMorph,
    MeshSimplify, MaterialReplace, SoftChain, CloneMorph, FirstPersonLegs
};
inline constexpr std::uint32_t kRowTypeLast = std::uint32_t(RowType::FirstPersonLegs);

struct RowRef
{
    RowType type = RowType::Mesh;
    Uid uid = 0;

    auto operator<=>(const RowRef&) const = default;
};

// One row of the Outliner tree and the rows under it. Child nodes a node owns (Mesh Edits of a mesh, Hitboxes,
// Hitbox Set renames) are in its own data, never rows of the tree.
struct OutlineItem
{
    RowRef row;
    std::vector<OutlineItem> children;
};

// The band of an Assembly prefab of this scope, and back; ModelDefinition holds none.
Band ScopeBand(PrefabScope scope);
std::optional<PrefabScope> BandScope(Band band);

using AnimCommand = compile::AnimCmdInput;
using AnimIkRule = compile::IkRuleInput;

enum class AnimNodeType : std::uint32_t
{
    Out, Clip, Animation, Sequence, WeightList, Command, Blend, Walk, Layer, PoseParam, ActivityModifier, IkLock, IkRule,
    IncludeModel, DeclareSequence, DeclareAnimation, KeyValues,
    // The Animation Outs of the assembly file `name` names, in this node's place; merged before the emit.
    PrefabOut,
    // A nested graph. Graph Input and Graph Output carry links across its border; its Outs compile in its place.
    Subgraph, GraphInput, GraphOutput,
    // Editor-only box around other nodes; it has no sockets and compiles to nothing.
    Frame,
    // A named state of the transition graph, which Sequences link as their entry and exit.
    Transition
};

// What a socket carries. Animation is a named `$animation`, usable wherever a clip is and as a reference.
// Modifier, IkLock and IkRule are entries a Sequence or Animation lists; one entry node can feed several.
// Transition feeds a Sequence's entry and exit.
// KeyValues is a Sequence entry: a `keyvalues` block, joined in list order when a Sequence lists several.
// Model and Declare feed Animation Out: an `$includemodel` and a `$declaresequence` slot, which a Layer may also
// name. DeclareAnim is a `$declareanimation` slot, usable wherever a named animation fills a sequence or grid.
enum class AnimSocket : std::uint8_t
{
    Clip, ClipSet, Animation, Weights, Sequence, Pose, Modifier, IkLock, IkRule, Model, Declare, DeclareAnim, KeyValues,
    Any, // a Subgraph interface socket that takes whatever is linked to it
    Transition
};
inline constexpr AnimSocket AnimSocketLast = AnimSocket::Transition;

// One socket of a Subgraph's interface.
struct AnimGraphSocket
{
    std::string name;
    AnimSocket kind = AnimSocket::Any;
};

// A DMX clip: which embedded source, which clip inside it, and the frames taken from it.
struct AnimClipData
{
    Uid source = 0;
    std::string clip;      // `blockname`; empty takes the first clip that is not the bind pose
    bool bindPose = false; // no source: the model's bind pose
    int startFrame = 0;
    int endFrame = -1;     // -1 runs to the end of the clip
};

// The options of one `$animation`, shared by the Animation node and the Sequence node (each clip linked straight to
// it or to its Blend).
struct AnimProps
{
    float fps = 30.0f;
    bool loop = false, snap = false, post = false, noForceLoop = false;
    bool fudgeLoop = false, noAutoIk = false, ignoreScale = false;
    int startLoop = 0;
    float startLoopPercent = 0.0f;
    int numFrames = 0; // 0 keeps the clip's own length
    bool originSet = false;
    math::Vector3 origin;
    bool anglesSet = false;
    math::Vector3 angles; // pitch, yaw, roll in degrees, as `angles` and `rotate` read them
    float scale = 1.0f;
    bool disableAnimBlocks = false, firstSectionLocal = false;
    float noStallFrames = 0.0f;
};

enum class AnimDeltaMode : std::uint32_t { None, Delta, PreDelta };

struct AnimSequenceData
{
    AnimProps anim;
    std::string activity;
    int activityWeight = 0; // 0 writes none
    bool hidden = false, autoPlay = false, realTime = false, snap = false, post = false;
    bool worldSpace = false, worldRelative = false;
    AnimDeltaMode delta = AnimDeltaMode::None;
    float fadeIn = 0.2f, fadeOut = 0.2f, exitPhase = 0.0f;
    std::string poseCycle, rootDriver;
    // `node` when both names are equal; `transition` otherwise, reversible for `rtransition`. A linked Transition
    // node replaces the typed name.
    std::string entryNode, exitNode;
    bool reversible = false;
    std::vector<compile::SeqEvent> events;
    std::vector<compile::SeqAnimTag> animTags;
};

struct AnimWeightEntry
{
    std::string bone;
    float weight = 0.0f;
    float posWeight = 0.0f;
    bool posSet = false; // false: the position weight follows the weight
};

struct AnimWeightData
{
    std::vector<AnimWeightEntry> entries;
};

// One pose parameter axis of a Blend node. `calc` measures the range from an attachment instead of min and max.
struct AnimBlendAxis
{
    std::string name;
    float min = 0.0f, max = 1.0f;
    bool wrap = false;
    float loop = 0.0f;
    bool calc = false;
    std::string attachment;
    int control = 0;
};

struct AnimBlendData
{
    int axes = 1; // 1 or 2
    AnimBlendAxis axis[2];
    int blendWidth = 0; // 0 lets the compiler choose
    // The animations a measured range reads, by name; a linked Animation node replaces the typed name.
    std::string reference, compare, center;
};

// A 3x3 grid whose cells are the nine directions; `move` names the two pose parameters.
struct AnimWalkData
{
    std::string xName = "move_x", yName = "move_y";
    float min = -1.0f, max = 1.0f;
    bool swapAxes = false;
};

struct AnimLayerData
{
    bool add = false; // addlayer; otherwise blendlayer
    float start = 0, peak = 0, tail = 0, end = 0;
    bool xfade = false, spline = false, noBlend = false, local = false;
    bool usePose = false;
    std::string poseParameter;
};

struct AnimNode
{
    Uid uid = 0;
    AnimNodeType type = AnimNodeType::Clip;
    float x = 0, y = 0;
    bool muted = false, collapsed = false;
    // Animation, Sequence, Clip, Weight List and Blend: the name other nodes and the compiler know it by.
    // Pose Param: the declared pose parameter it stands for. Activity Modifier: the modifier itself.
    // Include Model: the .mdl path below models/. Declare Sequence: the included sequence it declares.
    std::string name;

    AnimClipData clip;
    AnimProps animation;
    AnimSequenceData sequence;
    AnimWeightData weights;
    AnimCommand command;
    AnimBlendData blend;
    AnimWalkData walk;
    AnimLayerData layer;
    compile::IkLock ikLock; // its `name` is the IK chain
    AnimIkRule ikRule;
    std::string text; // Key Values: the block contents, kept verbatim
    // Prefab Out: the prefab Out number (1-based) each input replaces, in input order.
    std::vector<int> prefabOuts;
    Uid graph = 0; // the Subgraph holding the node, 0 for the root graph
    Uid parent = 0; // the enclosing Frame node, 0 when loose
    float width = 240.0f, height = 160.0f; // Frame only
    std::vector<AnimGraphSocket> graphInputs, graphOutputs;
};

// One declared pose parameter (`$poseparameter`). The order is the index the compiled model gives it.
struct AnimPoseParameter
{
    Uid uid = 0;
    std::string name;
    float min = 0.0f, max = 1.0f;
};

struct AnimLink
{
    Uid from = 0, to = 0;
    int fromSocket = 0, toSocket = 0;
};

// Settings categories that take their values from an Assembly prefab node (mdlasmprefab.cpp). Stored; append only.
enum class InheritCategory : std::uint32_t
{
    ModelDefinition, Skeleton, Lods, Physics, Meshes, ModelGroups, TextureGroups, MaterialMarkup, BoneMarkup,
    ProceduralBones, Jigglebones, IkData, Attachments, FaceMarkup, Hitboxes, PhysicsShapes, GameData
};
inline constexpr std::size_t kInheritCategoryCount = 17;

// The prefab node a category inherits from (0 = none) and the field keys it sets itself.
// A local switch the importing file puts on a node an Assembly prefab brings in: `original` is the node's uid in the
// prefab's merged document, `enabled` replaces the prefab's own state.
struct ImportedSwitch
{
    Uid prefab = 0;
    Uid original = 0;
    bool enabled = true;
};

struct CategoryInherit
{
    Uid prefab = 0;
    std::vector<std::string> overrides;
};

struct Document
{
    std::string game;
    ModelDefinition definition;
    // Render Definition, Bounding Box, View Box and Lighting Origin nodes in Outliner order.
    std::vector<DefinitionNodeEntry> definitionNodes;
    std::vector<SourceFile> sources;
    std::vector<MeshEntry> meshes;
    std::vector<MeshEditNode> meshEdits;
    std::vector<ModelGroup> groups;
    std::vector<TextureGroup> textureGroups;
    MaterialMarkup materials;
    std::vector<BoneDefinition> bones;
    std::vector<BoneFlagNode> boneFlags;
    std::vector<BoneContentsNode> boneContents;
    std::vector<Attachment> attachments;
    std::vector<Eyeball> eyeballs; // order is the eyeball index
    std::vector<EyelidNode> eyelids;
    std::vector<SetFlexNode> setFlexes;
    std::vector<CloneMorphNode> cloneMorphs;
    std::vector<SetBindPoseNode> setBindPoses;
    std::vector<HitboxSet> hitboxSets;
    PhysicsSettings physics;
    std::vector<PhysicsNode> physicsNodes;
    std::vector<BoneMarkupNode> boneMarkups;
    std::vector<JiggleChainOptimize> jiggleChainOptimizers;
    std::vector<SoftChainNode> softChains;
    std::vector<PrefabNode> prefabs;
    std::vector<LodNode> lods;
    std::vector<FirstPersonLegsNode> firstPersonLegs;
    LodSettings lodSettings;
    std::vector<FlexNode> flexNodes;
    std::vector<FlexLink> flexLinks;
    std::vector<FlexWrinkle> flexWrinkles;
    std::vector<FlexSplit> flexSplits;
    std::vector<std::string> flexLocalVars;
    std::vector<AnimNode> animNodes;
    std::vector<AnimLink> animLinks;
    std::vector<AnimPoseParameter> poseParameters;
    // The Outliner tree, one list per band. The node lists above follow its order (ApplyOutline).
    std::array<std::vector<OutlineItem>, kBandCount> outline;
    std::vector<Folder> folders;
    // Indexed by InheritCategory.
    std::array<CategoryInherit, kInheritCategoryCount> inherits;
    std::vector<ImportedSwitch> importedSwitches;

    // The first enabled node of `kind`, or null.
    const DefinitionNodeEntry* activeDefinitionNode(DefinitionNode kind) const
    {
        const auto found = std::ranges::find_if(definitionNodes, [kind](const DefinitionNodeEntry& node) {
            return node.kind == kind && node.enabled;
        });
        return found == definitionNodes.end() ? nullptr : &*found;
    }

    const ImportedSwitch* findImportedSwitch(Uid prefab, Uid original) const
    {
        const auto found = std::ranges::find_if(importedSwitches, [&](const ImportedSwitch& entry) {
            return entry.prefab == prefab && entry.original == original;
        });
        return found == importedSwitches.end() ? nullptr : &*found;
    }

    // Chunk tags this reader does not know and skipped; reported so nothing is dropped silently.
    std::vector<std::string> unknownChunks;

    // Set by MergePrefabs: the prefab files merged in, kept for the sources they embed, which stay in their file.
    std::vector<std::shared_ptr<const Document>> prefabFiles;
    std::map<Uid, const SourceFile*> inheritedSources; // by the uid the merged nodes reference, nested ones included

    // Also finds the sources inherited from prefab files.
    const SourceFile* findSource(Uid uid) const;
    const MeshEntry* findMesh(Uid uid) const;
    const MeshEditNode* findMeshEdit(Uid uid) const;
    const Folder* findFolder(Uid uid) const;
    const FlexNode* findFlexNode(Uid uid) const;
    const AnimNode* findAnimNode(Uid uid) const;
    HitboxSet* findHitboxSet(Uid uid);
    const BoneDefinition* findBoneDefinition(Uid uid) const;
    // The top-level definition `bone` sits in, or `bone` itself.
    const BoneDefinition& rootDefinition(const BoneDefinition& bone) const;
    // The parent bone of a definition: the nearest enabled definition around it that names a bone, else its own.
    const std::string& definedParent(const BoneDefinition& bone) const;
    // Every definition after the ones around it, otherwise in list order. A definition in a loop is left out.
    std::vector<const BoneDefinition*> definitionOrder() const;
    // False when the folder or one it sits in is switched off.
    bool folderActive(Uid folder) const;
};

// Reads an .mdlasm. Throws std::runtime_error with a plain message when the file cannot be used.
Document LoadDocument(const std::string& path);

// Calls `visit(item, band, parent)` for every row in Outliner order, a row before the rows under it; `parent` is null at
// the top of a band (Studio visitOutline).
template<class Visit>
void VisitOutline(const Document& document, Visit&& visit)
{
    const auto walk = [&](const auto& self, const std::vector<OutlineItem>& items, Band band,
                          const OutlineItem* parent) -> void {
        for (const auto& item : items) {
            visit(item, band, parent);
            self(self, item.children, band, &item);
        }
    };
    for (std::size_t band = 0; band < kBandCount; ++band) walk(walk, document.outline[band], Band(band), nullptr);
}

// Every row of a band in Outliner order, the rows under each row expanded (Studio bandRows).
std::vector<RowRef> BandRows(const Document& document, Band band);

// Sets the node lists from the tree: each list in Outliner order, the owner of nested definitions, the category of
// Meshes band edits and Assembly prefabs, and every node's `enabled` from its own switch and its folders' (Studio
// applyOutline).
void ApplyOutline(Document& document);

// The meshes and Meshes band edits in the order they apply: the Meshes band as the Outliner lists it, folders expanded,
// with each Assembly prefab's at its spot once merged (Studio meshBandOrder).
std::vector<Uid> MeshOrder(const Document& document);

// The Skeleton Edits of the Skeleton category and then those of Bone Markup, in Outliner order, disabled ones included
// (Studio everySourceEdits).
std::vector<const MeshEditNode*> EverySourceEdits(const Document& document);

} // namespace pulse::mdlasm

#endif // PULSEMODEL_MDLASMDOC_H
