// compile.h - PulseMDL
//
// The compile stage: mirrors stock studiomdl SimplifyModel pipeline Consumes the per-file Sources +
// script data, produces the CompiledModel the writers serialize.

#ifndef PULSEMDL_COMPILE_H
#define PULSEMDL_COMPILE_H

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "math/math.h"
#include "pulselimits.h"
#include "simplify.h"
#include "skeletonedit.h"
#include "source.h"

namespace pulse::compile {

namespace lim = pulse::limits;
using math::Vector2;
using math::Vector3;
using math::Vector4;
using math::Quaternion;
using math::RadianEuler;
using math::matrix3x4;

// attachment type bits. `type` is compile-time
// only and never written; `flags` goes to disk.
inline constexpr int kAttachIsAbsolute   = 0x0001; // "absolute" - local is in model space
inline constexpr int kAttachIsRigid      = 0x0002; // "rigid" - reparent to a vertex-bearing ancestor
inline constexpr int kAttachIsFromSource = 0x0004; // came from a source DMX, not the script
inline constexpr int kAttachIsDeclared   = 0x0008; // reserved by $declareattachment
inline constexpr int kAttachFlagWorldAlign = 0x10000; // ATTACHMENT_FLAG_WORLD_ALIGN

// one attachment point
struct Attachment {
    std::string name;
    std::string bonename;
    int bone = -1;
    int type = 0;  // kAttachIs* bits, compile-only
    int flags = 0; // written to mstudioattachment_t.flags
    matrix3x4 local;

    // $attachment vertex selectors: every vertex a listed flex group / morph /
    // material touches is averaged into one point. With any of these set,
    // `local`'s translation is a model-space OFFSET from that average instead
    // of the final position - GenerateVertexAveragedAttachments resolves it.
    std::vector<std::string> flexgroups;
    std::vector<std::string> flexmorphs;
    std::vector<std::string> materials;

    bool HasVertexSelectors() const {
        return !flexgroups.empty() || !flexmorphs.empty() || !materials.empty();
    }
};

// one eyeball. Authored values are the raw script numbers; the compile stage derives
// radius/zoffset/iris_scale and transforms org/up/forward into bone space.
struct Eyeball {
    std::string name;
    std::string bonename;
    int bone = -1;
    Vector3 org{};      // script model-space, then bone-space after setup
    bool center = false; // org is an offset (in final axes) from the material's bbox center
    std::string material;
    int model = -1;   // index into CompiledModel::models (owner)
    int mesh = -1;    // index into the owning model's meshes
    int texture = -1; // material index
    float radius = 0.0f;
    float zoffset = 0.0f;
    float iris_scale = 0.0f;
    Vector3 up{};
    Vector3 forward{};

    // lid data; -1 until an Eyelid binds them (or the dummy-desc fallback runs)
    int upperflexdesc[3] = {-1, -1, -1};
    int lowerflexdesc[3] = {-1, -1, -1};
    float uppertarget[3] = {0.0f, 0.0f, 0.0f};
    float lowertarget[3] = {0.0f, 0.0f, 0.0f};
    int upperlidflexdesc = -1;
    int lowerlidflexdesc = -1;
};

struct Mouth {
    std::string controller; // flexdesc name
    std::string bonename;
    int bone = -1;
    int flexdesc = -1;
    Vector3 forward{};
};

// one $definebone entry
struct ImportBone {
    std::string name;
    std::string parent; // "" = root
    matrix3x4 rawLocal;
    bool bPreAligned = false; // realign transform provided
    matrix3x4 srcRealign;     // identity unless bPreAligned
    bool bUnlocked = false;   // unlocked bones are appended AFTER the source union
};

struct BoneRealignEdit {
    Vector3 origin{}, angles{};
    bool hasOrigin = false, hasAngles = false;
    bool worldAxes = false, absolute = false;
    bool ignoreAnimation = false;
    bool affectChildren = false;
    int line = 0;
};

// Per-bone markup flags can be combined on the same bone.
struct BoneMarkup {
    std::string name;
    bool doNotCollapse = false; // $donotcollapse - force-keep through the cull
    bool isBonemerge = false;   // $bonemerge - BONE_USED_BY_BONE_MERGE
    bool noRealign = false;     // $norealign - disable this bone's realignment
    // $realignbone edits applied in script order, each from the previous result.
    // A bare (automatic) edit is kept alone; it never stacks with manual ones.
    std::vector<BoneRealignEdit> realigns;
};

// ---- procedural bones ----------------------------------------------------

// JiggleBone::flags (format/mdl.h JIGGLE_*, mirrored like the other flag sets
// in this header so compile.h stays free of the format headers).
inline constexpr int kJiggleIsFlexible = 0x01;
inline constexpr int kJiggleIsRigid = 0x02;
inline constexpr int kJiggleHasYawConstraint = 0x04;
inline constexpr int kJiggleHasPitchConstraint = 0x08;
inline constexpr int kJiggleHasAngleConstraint = 0x10;
inline constexpr int kJiggleHasLengthConstraint = 0x20;
inline constexpr int kJiggleHasBaseSpring = 0x40;
inline constexpr int kJiggleIsBoing = 0x80;

// one `jigglebonelist` entry. The bone is simulated by the engine, so it is tagged
// BONE_ALWAYS_PROCEDURAL: nothing animates it and it is skipped by the srcbonetransform table.
//
// Field names and defaults mirror mstudiojigglebone_t / exactly; the writer copies them straight
// across. Angles are stored in RADIANS (the script authors degrees), and boingImpactAngle is stored
// as a cosine.
struct JiggleBone {
    std::string bonename;
    int bone = -1; // resolved against the final bone table by MapJiggleBones

    int flags = 0;

    float length = 10.0f;
    float tipMass = 0.0f;

    float yawStiffness = 100.0f;
    float yawDamping = 0.0f;
    float pitchStiffness = 100.0f;
    float pitchDamping = 0.0f;
    float alongStiffness = 100.0f;
    float alongDamping = 0.0f;

    float angleLimit = 0.0f;

    float minYaw = 0.0f;
    float maxYaw = 0.0f;
    float yawFriction = 0.0f;
    float yawBounce = 0.0f;

    float minPitch = 0.0f;
    float maxPitch = 0.0f;
    float pitchFriction = 0.0f;
    float pitchBounce = 0.0f;

    float baseMass = 0.0f;
    float baseStiffness = 100.0f;
    float baseDamping = 0.0f;
    float baseMinLeft = -100.0f;
    float baseMaxLeft = 100.0f;
    float baseLeftFriction = 0.0f;
    float baseMinUp = -100.0f;
    float baseMaxUp = 100.0f;
    float baseUpFriction = 0.0f;
    float baseMinForward = -100.0f;
    float baseMaxForward = 100.0f;
    float baseForwardFriction = 0.0f;

    // Boing stays ZERO unless the script gives a `boing` block. seeds the fields above
    // unconditionally but seeds these five inside ParseBoingJiggle, so a non-boing jigglebone
    // writes zeros here.
    float boingImpactSpeed = 0.0f;
    float boingImpactAngle = 0.0f; // a cosine, not an angle
    float boingDampingRate = 0.0f;
    float boingFrequency = 0.0f;
    float boingAmplitude = 0.0f;
};

// A .mdlasm Jigglebone Chain Optimize node: the jigglebones it holds, each chain of them reduced to
// `outputBones` bones (jigglechains.h). `label` names the node in messages.
struct JiggleChainScope {
    std::string label;
    int outputBones = 1;
    std::vector<std::string> bones;
};

// one `triggerlist` entry. Everything here is already RADIANS/quaternions - the loader converts the
// authored degrees.
struct ProceduralBoneTrigger {
    // angular width of this trigger's influence, radians. The writer stores
    // 1/tolerance, computed in double.
    float tolerance = 0.0f;
    // driver orientation that fully activates this trigger, relative to the
    // driver's parent. With driverDelta it is authored as a delta from the
    // driver's bind pose until MapProceduralBones folds the bind pose in.
    Quaternion trigger{0.0f, 0.0f, 0.0f, 1.0f};
    bool driverDelta = false;
    // helper pose at full influence, relative to the helper's parent. Authored
    // as a DELTA from the helper's bind pose; MapProceduralBones folds the bind
    // pose in, so from that pass onward these are absolute parent-relative.
    Vector3 pos{};
    Quaternion quat{0.0f, 0.0f, 0.0f, 1.0f};
    // pos/quat are already parent-relative in full, so skip the bind-pose fold.
    // Per-trigger: one $driverbone block can mix `trigger` (the block's
    // local/absolute mode) with `posetrigger` (always absolute).
    bool absolutePose = false;
    // .mdlasm only: the trigger's place in its node, from 1, for messages.
    int number = 0;
};

// one `animconstraintlist` entry. The helper bone's pose is interpolated between the triggers
// according to how closely the driver bone matches each trigger orientation.
//
// Like a jigglebone the helper is tagged BONE_ALWAYS_PROCEDURAL - the engine
// owns it, so it carries no animation data and no srcbonetransform.
struct ProceduralBone {
    std::string helpername; // driven bone
    std::string drivername; // control bone whose rotation is tested
    int helper = -1;        // resolved by MapProceduralBones
    int driver = -1;

    // Parent names are optional in the script. MapProceduralBones fills an
    // empty one from the resolved skeleton; RemapProceduralBones then checks
    // the recorded parent still matches, which is what catches a bone that
    // collapsed out from under the constraint.
    std::string helperparentname;
    std::string driverparentname;

    // false lets a name match a skeleton bone's dotted suffix ("Bip01_R_Thigh"
    // resolves "ValveBiped.Bip01_R_Thigh") - the VRD form only.
    bool strictName = true;

    // Set by the .mdlasm loader: entries sharing a helper are chained instead of the engine reading only one.
    bool chain = false;
    // Set by the .mdlasm loader when the helper is also a jigglebone: GhostJiggleHelpers moves the entry onto a
    // `<helper>_helper` bone above it.
    bool jiggleHelper = false;

    // $driverbone only. input scales the driver's rotation from bind, output
    // scales the helper pose from bind. 1.0 is skipped entirely.
    float influenceInput = 1.0f;
    float influenceOutput = 1.0f;

    // Set by the .mdlasm loader: the triggers are target poses, replaced with fitted ones (triggerfit.h) once their
    // frames are final. A driver twist of up to twistRange either way, in radians, does not change the pose.
    bool smartBlend = false;
    float twistRange = 0.0f;

    std::vector<ProceduralBoneTrigger> triggers;
};

// one aim-at procedural bone. The engine rotates the bone so its aimvector points at a target
// attachment or bone, so like the other procedural kinds it is tagged BONE_ALWAYS_PROCEDURAL.
//
// stock studiomdl's g_aimatbones is a zero-initialized global, so an absent <aimvector>/<upvector>
// really does write zeros - the defaults below match.
struct AimAtBone {
    std::string bonename;   // the driven bone
    std::string parentname; // "" = derive from the resolved skeleton
    std::string aimname;    // an attachment name, else a bone name

    int bone = -1;
    int parent = -1;
    // An attachment target wins over a bone of the same name and picks
    // STUDIO_PROC_AIMATATTACH; aimBone (STUDIO_PROC_AIMATBONE) is the fallback.
    int aimAttach = -1;
    int aimBone = -1;

    Vector3 aimvector{};
    Vector3 upvector{};
    Vector3 basepos{};
    // $driveraimat does not ask for a base position: MapAimAtBones seeds it from the bone's rest
    // pose once the skeleton is final. The VRD form states it outright, so it opts out.
    bool autobasepos = false;
    // see ProceduralBone::strictName
    bool strictName = true;
};

// bone_cull_type: how hard the skeleton is pruned of bones nothing references.
// A bone is "referenced" when something other than plain vertex weighting needs
// it - animation, IK, an attachment, bonemerge, a flex driver, $donotcollapse.
// Skinning alone never saves a bone: a skin-only bone folds its weights into
// its parent.
enum class BoneCullType {
    Aggressive = 0, // drop every unreferenced bone, reparenting its children
    LeafOnly = 1,   // drop unreferenced bones only while they have no children
    None = 2,       // keep everything (non-skeletal bones excepted - exporter noise)
    Skinned = 3,    // aggressive, but a bone with vertex weights is always kept
};

// global bone table entry
struct Bone {
    std::string name;
    int parent = -1;
    int flags = 0;
    int group = 0; // hitgroup
    bool isNonSkeletal = false;
    bool bPreDefined = false;  // created by a locked $definebone (not a source)
    bool bDontCollapse = false;
    bool bPreAligned = false;  // $definebone provided the realign - RealignBones skips it
    bool skinned = false;      // weighted by an active-model vertex (not inherited from children)
    bool alignToParent = false; // jigglebone helper or its chain link: RealignBones keeps it on its parent's axes
    int physicsbone = 0;       // index into the .phy solid list; 0 with no physics
    Vector3 pos;      // local, rebuilt from boneToPose
    RadianEuler rot;  // local, rebuilt from boneToPose
    matrix3x4 rawLocal;
    matrix3x4 boneToPose;
    matrix3x4 poseToBone;
    // RealignBones always computes this, even with no $realignbones: it is
    // Invert(boneToPose)*boneToPose - a NOISY near-identity, not exact.
    matrix3x4 srcRealign;
    Vector3 posscale{1.0f / 32.0f, 1.0f / 32.0f, 1.0f / 32.0f};
    Vector3 rotscale{1.0f / 32.0f, 1.0f / 32.0f, 1.0f / 32.0f};
    // total world travel of this bone across every animation, per axis. Only
    // read by the automatic $bonesaveframe pass (minZeroFramePosDelta).
    Vector3 posrange{0.0f, 0.0f, 0.0f};
    Quaternion qAlignment{0, 0, 0, 0}; // zero unless $limitrotation
    Vector3 bmin, bmax; // auto-hitbox extents (bone local)
    std::string surfaceprop; // empty = model default
    int contents = 0;        // resolved word, filled by ApplyJointContents
};

// per-channel RLE data for one bone in one section
struct AnimChannels {
    int num[6] = {};
    std::vector<uint16_t> data[6]; // raw mstudioanimvalue_t words
};

// $weightlist. Entries as authored; the resolved per-global-bone arrays are built by
// buildAnimationWeights.
struct WeightList {
    std::string name;
    struct Entry {
        std::string bone;
        float weight = 0;
        float posweight = 0;
    };
    std::vector<Entry> entries;
    // resolved per global bone (index into CompiledModel::bones)
    std::vector<float> weight;
    std::vector<float> posweight;
};

struct PoseParam {
    std::string name;
    float min = 0;
    float max = 0;
    int flags = 0; // STUDIO_LOOPING
    float loop = 0;
};

// $ikchain; numlinks fixed at 3 by LinkIKChains
struct IkChain {
    std::string name;
    std::string bonename; // end bone (ankle/foot); links walk parents
    struct Link {
        int bone = -1;
        Vector3 kneeDir; // only link[0] ever authored
    };
    Link link[3];
    float height = 18.0f;
    float radius = 0.0f; // pad / 2
    float floor = 0.0f;
    Vector3 center;
};

// sequence iklock / $ikautoplaylock
struct IkLock {
    std::string name; // chain name until resolved
    int chain = -1;
    float flPosWeight = 0;
    float flLocalQWeight = 0;
};

// per-frame ik error samples + compressed streams
struct AnimStream {
    struct Sample {
        Vector3 pos;
        Quaternion q;
    };
    std::vector<Sample> error; // numerror entries
    float scale[6] = {};
    int numanim[6] = {};
    std::vector<uint16_t> data[6]; // raw mstudioanimvalue_t words
};

// one ik rule on an animation
struct IkRule {
    int chain = 0;
    int index = 0;
    int type = 0; // IK_*
    int slot = 0;
    std::string bonename;   // touch target (IK_SELF); "" = worldspace
    std::string attachment; // IK_ATTACHMENT world attachment name
    // the QC parser sets contact = -1 on every PARSED rule - mirrored by InIkRule - while auto
    // IK_RELEASE rules keep the zeros).
    int bone = 0;
    Vector3 pos;
    Quaternion q{0, 0, 0, 0};
    float height = 0;
    float floor = 0;
    float radius = 0;
    int start = 0, peak = 0, tail = 0, end = 0; // frames (-1 = unset)
    int contact = 0;
    bool usesequence = false;
    bool usesource = false;
    // autosteps: expand into autostepsCount footstep rules by detecting foot
    // contacts on `bonename`, before the frame-range cascade in ProcessIKRules.
    bool autosteps = false;
    int autostepsCount = 0;
    int flags = 0;
    AnimStream errorData;
};

// `localhierarchy <bone> <parent>`: reparent one bone to another over a frame
// range. The pose in the new parent's space is compressed like ik error.
struct LocalHierarchy {
    int bone = -1;
    int newparent = -1; // -1 = worldspace
    int start = -1, peak = -1, tail = -1, end = -1; // frames (-1 = unset)
    AnimStream localData;
};

struct AutoLayer {
    std::string name; // target sequence name
    int sequence = -1;
    int flags = 0; // STUDIO_AL_*
    // pose parameter index when STUDIO_AL_POSE; stock studiomdl callocs the sequence, so a layer
    // without a pose parameter writes iPose = 0 (not -1)
    int pose = 0;
    float start = 0, peak = 0, tail = 0, end = 0; // frames until write-time conversion
};

// `transformbone <bone> [origin x y z] [angles p y r]`: one bone's offset,
// applied to every frame of the clip and never weighted - it moves the whole
// clip rather than blending into part of it. Payload of AnimCmd::TransformBone.
struct AnimBoneTransform {
    std::string bone;
    Vector3 origin{};      // added to the local translation (parent space)
    RadianEuler angles{};  // composed onto the local rotation (the bone's space)
    bool originSet = false, anglesSet = false;
};

// One `discardchannels` entry. Axes are STUDIO_X|Y|Z bits (1, 2, 4).
// A named bone with no axes is dropped from the clip entirely (wholeBone).
struct ChannelDiscard {
    std::string bone; // "" = every bone
    int posAxes = 0;
    int rotAxes = 0;
    bool wholeBone = false;
};

// per-animation command
struct AnimCmd {
    enum Kind { Weights, Subtract, Reverse, FixupLoop, Angle, Align, Match,
                MatchBlend, WorldspaceBlend, AppendAnim, BoneDriver,
                Motion, RefMotion, CopyPose, TransformBone, NumFrames,
                IkFixup, LocalHierarchy, Derivative, NoAnim, LinearDelta,
                Compress, CounterRotate, ForceBonePosRot, MatchPosition,
                DiscardChannels } kind = Weights;
    int weightlistIndex = 0; // Weights: index into CompileInput::weightlists+1 space
    int numframes = 0;       // NumFrames: the length to clip or pad to
    int subtractAnim = -1;   // Subtract: index into CompiledModel::anims
    int subtractFrame = 0;
    int subtractFlags = 0; // STUDIO_POST for "subtract", 0 for "presubtract"
    int fixupStart = 0;    // FixupLoop: negative, frames back from the end
    int fixupEnd = 0;      // FixupLoop: positive, frames in from the start
    float angle = 0.0f;    // Angle: `rotateto`, degrees
    // Align/Match: the reference animation, plus (Align) which bone to line up,
    // which motion components to match, and the frame of each animation
    int refAnim = -1;      // Align/Match/AppendAnim
    std::string alignBone; // Align/BoneDriver: "" = the root bone
    int motiontype = 0;    // STUDIO_X/Y/Z/XR/YR/ZR bits; MatchPosition: axes to zero
    int srcframe = 0;
    int destframe = 0;
    // BoneDriver: overwrite one position axis of a bone, flat across the clip
    // or smoothstep-ramped over start/peak/tail/end
    int driverAxis = 0;
    float driverValue = 1.0f;
    bool driverAll = true;
    int driverStart = 0, driverPeak = 0, driverTail = 0, driverEnd = 0;
    // MatchBlend: how many frames either side of destframe the match ramps over
    int matchPre = 0, matchPost = 0;
    // Motion/RefMotion (walkframe / walkalignto): extract motion up to endFrame
    int motionEndFrame = 0;
    // WorldspaceBlend: `worldspaceblendloop` pulls from a looping source, so it
    // samples by cycle instead of taking one fixed frame
    bool worldLoops = false;
    // CopyPose: hold refAnim's frame srcframe across destframe..copyEndFrame,
    // smoothstep-faded over fadeIn/fadeOut frames either side of that range.
    // copyPos/copyRot pick which channels are taken; both by default.
    // copyBindPose: the source is the compile's own bind pose, not a clip -
    // refAnim is unused and nothing can have edited it
    bool copyBindPose = false;
    int copyEndFrame = 0;
    float fadeIn = 0.0f, fadeOut = 0.0f;
    bool copyPos = true, copyRot = true;
    AnimBoneTransform xform; // TransformBone
    IkRule ikfixup;          // IkFixup: the rule this command bakes in
    // LocalHierarchy: alignBone is the bone, parentBone its new parent
    // ("" = worldspace), driverStart/Peak/Tail/End the frame range (-1 = unset)
    std::string parentBone;
    float derivativeScale = 1.0f; // Derivative
    bool keepDuration = false;    // NoAnim: keep frames, don't zero
    bool splineDelta = false;     // LinearDelta: ease the baseline
    int compressFrames = 0;       // Compress: frameskip
    // CounterRotate/ForceBonePosRot: bone in `alignBone`. Angle triples are
    // authored degrees (pitch, yaw, roll), converted at apply.
    bool counterHasTarget = false;
    Vector3 counterAngles;
    bool forceDoPos = false, forceDoRot = false, forceRotLocal = false;
    Vector3 forcePos, forceRot;
    std::vector<ChannelDiscard> discards; // DiscardChannels
};

// one extracted motion segment - written as mstudiomovement_t. Produced by motion extraction, one
// per motion command.
struct LinearMove {
    int endframe = 0;
    int flags = 0;      // the motiontype that produced it
    float v0 = 0.0f;    // speed at the segment start
    float v1 = 0.0f;    // speed at the end
    Vector3 pos{};      // accumulated position at endframe
    RadianEuler rot{};  // accumulated rotation at endframe
    Vector3 vector{};   // normalized direction of travel
};

// $animationcullmethod: which $animations are dropped before the pipeline runs. Replaces stock
// studiomdl's -cullanims launch option, whose cull is what Aggressive does. See CullAnimations in
// compile.cpp.
//
// Only animations are ever removed - a cull never drops a sequence, and a
// sequence whose animations all survive is bit-identical to an unculled build.
enum class AnimCullMethod {
    Aggressive = 0, // duplicates, then every animation no sequence reaches
    Duplicates = 1, // merge identically-defined animations only
    None = 2,       // ship every animation the script declared
};

struct Anim {
    std::string name;     // "@<seq>" for implied animations
    source::Source* src = nullptr;
    std::string animationname; // source anim to sample ("" = none)
    int startframe = 0;
    int endframe = 0;
    int numframes = 1;
    float fps = 30.0f;
    int flags = 0;
    int motiontype = 0;
    float scale = 1.0f;
    bool ignorescale = false;
    bool fudgeloop = false;          // append the missing duplicate end frame
    int looprestart = 0;             // realignLooping: rotate the clip
    float looprestartpercent = 0.0f;
    bool isOverride = false;  // $declareanimation slot
    bool doesOverride = false;
    bool isBindPose = false;  // sanim comes from the bone table, not from src
    bool noAutoIK = false;
    bool nocull = false;      // `nocull`: exempt from $animationcullmethod
    // motion extraction output (piecewisemove); motionrollback is how far back
    // a non-looping clip starts its extraction, in seconds
    std::vector<LinearMove> piecewisemove;
    float motionrollback = 0.3f;
    std::vector<AnimCmd> cmds; // executed in order by ProcessAnimations
    std::vector<IkRule> ikrules;
    std::vector<LocalHierarchy> localhierarchy;
    Vector3 adjust;       // $origin shift
    RadianEuler rotation; // g_defaultrotation unless delta
    std::vector<float> weight;    // per global bone
    std::vector<float> posweight; // per global bone
    // sanim[frame][globalbone]
    std::vector<std::vector<source::SrcBonePose>> sanim;
    // demand loading ($animblocksize) - see CompileInput::animblocksize
    bool disableAnimblocks = false;
    bool isFirstSectionLocal = false;
    float numNostallFrames = 0.0f;
    // compression output
    int sectionframes = 0;
    int numsections = 1;
    std::vector<std::vector<AnimChannels>> anim; // [section][bone]
    Vector3 bmin, bmax;
};

// one $sequence `event <name> <frame> [options]` (mstudioevent_t). A numeric
// name is an old-style id; anything else is written by name with
// NEW_EVENT_STYLE. Shared by CompileInput::InSequence and Sequence - the writer
// needs exactly what the script said.
struct SeqEvent {
    std::string name;
    int frame = 0;
    std::string options; // char[64] on disk
};

// one $sequence `animtag <name> <cycle>` (mstudioanimtag_t). The tag id is
// resolved at runtime, so only the name and cycle come from the script.
struct SeqAnimTag {
    std::string name;
    float cycle = 0.0f;
};

struct Sequence {
    std::string name;
    std::string activityname; // written to szactivitynameindex
    int flags = 0;
    int activity = -1;
    int actweight = 0;
    float fadeintime = 0.2f;
    float fadeouttime = 0.2f;
    float exitphase = 0.0f;
    // rootdriver: the name is carried so the bone can be resolved once the
    // final bone table exists; the writer only sees the index
    std::string rootdriverBone;
    int rootDriverBone = 0;
    // calcblend, resolved: attachment index (-1 = authored `blend` range) and
    // the motion control the pose value is read from
    int paramattachment[2] = {-1, -1};
    int paramcontrol[2] = {0, 0};
    int paramanim = -1;     // blendref, index into CompiledModel::anims
    int paramcompanim = -1; // blendcomp
    int paramcenter = -1;   // blendcenter
    int groupsize[2] = {1, 1};
    int paramindex[2] = {-1, -1};
    float paramstart[2] = {0, 0};
    float paramend[2] = {0, 0};
    int numblends = 1;
    std::vector<int> animIndices; // groupsize[0]*groupsize[1] entries into anims
    std::vector<float> param0; // posekeys along x (per grid column)
    std::vector<float> param1; // posekeys along y (per grid row)
    std::vector<AutoLayer> autolayers;
    std::vector<IkLock> iklocks;
    std::vector<SeqEvent> events;
    std::vector<SeqAnimTag> animtags;
    std::vector<std::string> activitymodifiers; // lowercased at parse
    std::string keyvalues;                      // raw text block, "" = none
    // transition graph, 1-based node ids (0 = no node)
    int entrynode = 0;
    int exitnode = 0;
    int nodeflags = 0; // 1 = the transition is reversible ($rtransition)
    int numikrules = 0; // max over the blend grid's anims
    int cycleposeindex = 0;
    std::vector<float> weight;    // per global bone
    Vector3 bmin, bmax;
};

// built by the loader's registration pass, consumed by RemapVertexAnimations in the compile stage
// and the mdl writer)

// $flexcullmethod: how hard the flex tables are pruned after registration. Replaces stock
// studiomdl's -cullmorphs / -cullflex launch options, which are both folded into Aggressive. See
// CullFlex in compile.cpp.
//
// Aggressive is reachability-based, and a morph is only reachable through a
// flex rule: a model whose delta states carry no rig (no $datamodelflexes, no
// hand-authored $flexrule) has nothing driving them and loses all of them.
enum class FlexCullMethod {
    Aggressive = 0, // duplicates, then drop everything nothing can reach
    Duplicates = 1, // merge same-name controllers, drop repeated rules only
    None = 2,       // ship everything the script and the DMX rig registered
    RulesOnly = 3,  // aggressive, but every flex controller survives (default)
};

struct FlexDesc {
    std::string name; // FACS name (string table)
};

struct FlexController {
    std::string name;
    std::string type; // flex group ("default"); falls back to the name
    float min = 0.0f;
    float max = 1.0f;
};

// one RPN op (matches mstudioflexop_t; d is a raw 4-byte union on disk)
struct FlexOp {
    int op = 0;
    union {
        int index;
        float value;
    } d{};
};

struct FlexRule {
    int flex = 0; // flexdesc index
    std::vector<FlexOp> ops;
};

// one flexkey = one morph target on one model
struct FlexKey {
    source::Source* source = nullptr;
    std::string animationname; // delta state (morph) name
    int imodel = 0;            // flattened model index (blanks included)
    int flexdesc = 0;
    int flexpair = 0; // stereo: flexdesc = "<name>L", flexpair = "<name>R"
    float target0 = 0.0f;
    float target1 = 1.0f;
    float target2 = 10.0f;
    float target3 = 11.0f;
    float split = 0.0f;
    float decay = 1.0f;
    int frame = 0;
    // filled by RemapVertexAnimations (compile stage)
    std::vector<source::SrcVertAnim> vanim;
    uint8_t vanimtype = 0; // STUDIO_VERT_ANIM_NORMAL/WRINKLE
};

// one `BoneMorphDriverControl`: a bone translation component drives a flex controller over
// [min,max] -> [0,1].
struct BoneFlexDriverControl {
    std::string controllername;
    int component = 0; // fmt::STUDIO_BONE_FLEX_TX/TY/TZ
    float min = 0.0f;
    float max = 1.0f;
    int flexControllerIndex = -1; // resolved by TagFlexDriverBones
};

// one `BoneMorphDriver`, keyed by bone name
struct BoneFlexDriver {
    std::string bonename;
    int bone = -1; // resolved by MapFlexDriverBonesToGlobalBoneTable
    std::vector<BoneFlexDriverControl> controls;
};

// ---- physics -------------------------------------------------------------
// Collision geometry resolving to one physics bone forms a single body;
// geometry spanning multiple physics bones forms a ragdoll.

// How a shape gets its geometry. Both kinds live in the same
// `physicsshapelist`; the element's class name picks the kind.
enum class PhysicsShapeKind {
    FromFile,   // "PhysicsShapeFromFile"   - an authored collision mesh
    FromRender, // "PhysicsShapeFromRender" - hulls generated off the render mesh
    Primitive,  // $physicsshape primitive - one box/sphere/capsule hull on parentBone
};

// How a `PhysicsShapeFromFile` maps its source's skinning onto the model.
enum class PhysicsImportType {
    Skinned = 0,   // keep the source's own joints - the mesh is already rigged
    ToOneBone = 1, // reskin every part onto parent_bone, whatever it was rigged to
    OneBoneOnly = 2, // keep only the geometry on parent_bone, discard the rest
};

enum class PhysicsBuildMode {
    Auto,
    Single,
    Ragdoll,
};

// one shape in `physicsshapelist` - a source of collision geometry.
//
// FromFile and FromRender share enough (the offset/scale framing, the naming,
// the convex budget) that splitting them into two structs would duplicate the
// plumbing through the whole compile stage for the sake of a handful of unused
// fields. `kind` says which half is live.
struct PhysicsShape {
    PhysicsShapeKind kind = PhysicsShapeKind::FromFile;
    std::string name;

    // ---- shared framing, applied to the gathered geometry in source space ---
    Vector3 offsetOrigin{};
    Vector3 offsetAngles{};           // degrees, pitch yaw roll
    bool offsetAnglesSet = false;
    float importScale = 1.0f;

    // the bone the geometry parents to. Required for FromRender, and for
    // FromFile under import types 1 and 2.
    std::string parentBone;

    // Authored collision source, or the selected render source; null uses all render sources.
    source::Source* source = nullptr;

    // ---- FromFile ---------------------------------------------------------
    PhysicsImportType importType = PhysicsImportType::Skinned;
    bool concave = false;             // split disjoint mesh islands into pieces
    int maxConvex = lim::kMaxConvexPieces;
    bool remove2d = false;

    // ---- FromRender -------------------------------------------------------
    // Fraction of each generated hull's natural vertex count to keep; 1 keeps
    // the full hull (capped at lim::kMaxHullVerts).
    float decimationFactor = 0.22f;
    float concavity = 0.04f;          // [0..1], lower = tighter fit, more pieces
    int maxHulls = 0;                 // piece ceiling, not a target; 0 = lim::kMaxConvexPieces
    int maxDepth = 4;
    // minimum weight a vertex must carry on a kept bone for its face to join
    // this body. Smooth-skinned meshes need this well below the default.
    float cullWeight = 0.42f;
    // bones whose weighted geometry joins this body beyond parentBone
    std::vector<std::string> extraSkinnedBones;
    // rendermeshes to leave out of the generation, resolved to their sources -
    // an exclusion list, so by default every body's render geometry is used
    std::vector<std::string> exceptionMeshNames;
    std::vector<const source::Source*> exceptionSources;

    // ---- Primitive --------------------------------------------------------
    std::vector<Vector3> primitivePoints; // tessellated, scaled, in parentBone space
};

// one axis of a `PhysicsJoint` constraint
struct PhysicsJointAxis {
    int axis = 0;      // 0 = x, 1 = y, 2 = z
    int type = 0;      // 0 = free, 1 = limit, 2 = fixed
    float min = 0.0f;
    float max = 0.0f;
    float friction = 1.0f; // an omitted `friction` on an axis, not "no friction"
};

// one `PhysicsJoint` - ragdoll constraint on a bone. Parsed by the loader,
// consumed when the ragdoll is built.
struct PhysicsJoint {
    std::string bonename;
    int bone = -1; // resolved by BuildCollisionModel
    std::vector<PhysicsJointAxis> axes;
};

// one `PhysicsMarkup` - per-body override, keyed by bone. Every field except
// the bone is optional and falls back to the physicsmodifierlist default, so
// each carries a *Set flag: an authored 0 must beat the default.
//
// The ragdoll body-partitioning fields live here rather
// than on PhysicsJoint because "this bone does / does not get its own body" is
// a body decision, and a markup child is already the one-entry-per-bone place
// to say it. QC authored the merge on the parent ($jointmerge parent child);
// we author it on the child (`merge_into` names the parent) so a bone still
// only ever appears once in the list.
struct PhysicsMarkup {
    std::string name;
    std::string bonename;
    float massBias = 1.0f;    bool massBiasSet = false;
    float mass = 0.0f;        bool massSet = false;   // fixed kg, outside $mass
    float inertia = 1.0f;     bool inertiaSet = false;
    float damping = 0.0f;     bool dampingSet = false;
    float rotdamping = 0.0f;  bool rotdampingSet = false;
    bool skip = false;            // $jointskip - this bone gets no body
    std::string mergeInto;        // $jointmerge - fold this bone into that one
};

// one allowed collision pair ($jointcollide). Symmetric, so it is stored on
// neither bone's markup - the .phy holds a flat pair list and so do we.
struct PhysicsCollidePair {
    std::string a;
    std::string b;
};

// one built physics body - what becomes a `solid { }` in the .phy
struct PhysicsSolid {
    std::string name;
    std::string parent;      // empty for the root body
    int parentIndex = -1;    // parent's solid index, -1 = no parent
    int bone = 0;
    float volume = 0.0f;
    float surfaceArea = 0.0f;
    float massBias = 1.0f;
    float fixedMass = -1.0f; // markup `mass`, -1 = share $mass by volume
    float mass = 1.0f;    // computed at write time from volume share
    float damping = 0.0f;
    float rotdamping = 0.0f;
    float inertia = 1.0f;
    float drag = -1.0f;   // -1 = omit the key entirely
    std::string surfaceprop;
    std::vector<uint8_t> blob; // serialized IVP compact surface
    // ragdoll constraint on the joint between this body and its parent, resolved from
    // physicsjointlist. An axis nobody constrained stays 0/0/0 - locked, matching stock studiomdl's
    // memset - so the defaults here are NOT "free".
    float axisMin[3] = {0, 0, 0};
    float axisMax[3] = {0, 0, 0};
    float axisFriction[3] = {0, 0, 0};
};

struct HitBox {
    std::string bonename; // authored; SetupHitBoxes resolves it into `bone`
    int bone = 0;
    int group = 0;
    Vector3 bmin, bmax;
    Vector3 angOffset;          // OBB rotation, (pitch yaw roll) DEGREES on disk
    float capsuleRadius = 0.0f; // 0 = box, not a capsule
    std::string name; // empty = unnamed
};

struct HitboxSet {
    std::string name;
    std::vector<HitBox> hitboxes;
};

// final per-model render data
struct LodVertex {
    source::SrcBoneWeight boneweight; // capped to kMaxBoneWeights, sorted desc
    Vector3 position;
    Vector3 normal;
    Vector2 texcoord;
    Vector4 tangentS;
    int lodFlag = 1; // bit per LOD that references this vertex
};

// one entry of a $lod / $shadowlod block. Which fields matter depends on the list it lives in.
struct LodReplacement {
    std::string src;                  // as authored, for messages
    std::string dst;
    source::Source* srcSource = nullptr; // replacemodel/decimatemodel: the model matched
    source::Source* source = nullptr;    // replacemodel: the geometry to swap in
    float decimation = 1.0f;             // decimatemodel factor
};

// one $lod / $shadowlod block. Index 0 is the implicit root LOD the loader always creates.
struct ScriptLod {
    float switchValue = 0.0f; // -1 = $shadowlod
    std::vector<LodReplacement> modelReplacements;
    std::vector<LodReplacement> generateLods;      // decimatemodel
    std::vector<LodReplacement> boneReplacements;  // replacebone
    std::vector<LodReplacement> boneTreeCollapses; // bonetreecollapse
    std::vector<LodReplacement> materialReplacements;
    std::vector<LodReplacement> materialSubstringReplacements;
    std::vector<LodReplacement> meshRemovals;
    // removemeshsubstring: drop any mesh whose material base name CONTAINS the
    // stored substring, case-insensitively
    std::vector<LodReplacement> meshSubstringRemovals;
    float smallMeshLimit = 0.0f;
    std::vector<source::Source*> smallMeshSources;
    bool collapseJiggleBones = false;
    bool collapseProceduralBones = false;
    bool facialAnimation = true;     // cleared by nomorphs/nofacial
    // use_shadowlod_materials, only ever set on a $shadowlod block
    bool useShadowLodMaterials = false;
    bool skeletalAwareDecimation = false; // use_skeletalaware_decimation
    float decimateAllFactor = -1.0f; // decimateallmodel, <= 0 = unset
    std::optional<source::SimplifySettings> simplify; // .mdlasm whole-model simplification; a .qc never sets it
    // .mdlasm Remove Components, applied before `simplify`: models or fused parts left out, and material names
    // (matched by file base name, any case) whose faces leave every model.
    std::vector<const source::Source*> removedSources;
    std::vector<std::string> removedMaterials;
    bool IsShadow() const { return switchValue < 0.0f; }
    bool HasDecimateAll() const { return decimateAllFactor > 0.0f; }
};

// One output mstudiomesh_t. Usually one per material, but a material holding
// more than lim::kMaxMeshVerts verts is split across several - origMeshVertID
// in the .vtx is a uint16 mesh-relative index, so a mesh cannot address past
// that. Several meshes sharing a material index is legal: nothing picks between
// meshes (only bodyparts are selectable), so the renderer draws them all.
struct OutMesh {
    int material = 0;
    int vertexoffset = 0; // into Model::vertices
    int numvertices = 0;
    // per script LOD, this mesh's triangles, mesh-relative to vertexoffset.
    // Empty where the LOD does not draw the mesh (removemesh, or the LOD's
    // source carries no geometry for the material).
    std::vector<std::vector<source::SrcFace>> lodFaces;
};

struct Model {
    std::string name; // "blank" for the empty choice
    source::Source* source = nullptr;
    // vertex dictionary shared by every LOD
    std::vector<LodVertex> vertices;
    std::vector<source::SrcFace> faces;                 // LOD 0, mesh-relative
    std::vector<source::SrcMesh> meshes;                // by material, sized to kMaxSkins
    // what the writers emit: mesh order and vertex ranges, after any oversized
    // material has been split (BuildOutputMeshes)
    std::vector<OutMesh> outMeshes;
    float boundingradius = 0.0f;
    // per script LOD: the geometry that LOD draws (null = model removed there)
    std::vector<source::Source*> lodSources;
    // per script LOD: source vertex index -> mesh-relative dictionary index, sized to that LOD
    // source's globalVertices
    std::vector<std::vector<int>> meshVertIndexMaps;
};

struct BodyPart {
    std::string name;
    int base = 1;
    std::vector<int> modelIndices; // into CompiledModel::models
};

// $modelgrouppreset, resolved against the finished bodypart bases
struct BodyGroupPreset {
    std::string name;
    int value = 0;
    int mask = 0;
};

// one $bonesaveframe entry: which components of this bone are kept in the
// zero-frame cache that stands in for a not-yet-loaded .ani block.
struct BoneSaveFrame {
    std::string name;
    bool savePos = false;
    bool saveRot = false;   // Quaternion32, or 64 with `cachehighres`
    bool saveRot64 = false; // always Quaternion64
};

struct CompiledModel {
    std::string outname; // e.g. "testmodel/testcube" (no extension)
    bool forceWriteVertexData = false; // $forcewritevertexdata - save the empty .vvd/.vtx when there is no geometry
    int gflags = 0;
    uint8_t constDirectionalLightDot = 0;
    uint8_t numAllowedRootLods = 0;
    float mass = 1.0f;
    std::string surfaceprop = "default";
    std::string keyvalues; // $keyvalues text block, "" = none
    int contents; // CONTENTS_SOLID
    Vector3 eyeposition;
    Vector3 illumposition;
    // studiohdr2: 1-based attachment index the illumination position follows,
    // 0 = the static illumposition above ($illumposition with a bone)
    int illumpositionattachment = 0;
    Vector3 bbox[2];      // hull, from sequence 0 unless $bbox
    bool bboxset = false;
    Vector3 cbox[2];      // view clip, zeros unless $cbox
    bool cboxset = false;
    float maxEyeDeflection = 0;

    std::vector<Bone> bones;
    std::vector<Attachment> attachments;
    std::vector<Eyeball> eyeballs; // script order; all on the single $model
    std::vector<Mouth> mouths;     // indexed by the script's mouth index
    std::vector<Anim> anims;
    std::vector<Sequence> sequences;
    // transition graph: node names, plus the numxnodes^2 "next node on the way
    // from i to j" byte matrix (MakeTransitions)
    std::vector<std::string> xnodenames;
    std::vector<uint8_t> xnode; // row-major, xnodenames.size() square
    std::vector<HitboxSet> hitboxsets;
    std::vector<Model> models;
    std::vector<BodyPart> bodyparts;
    std::vector<BodyGroupPreset> bodygrouppresets;
    // $lod / $shadowlod blocks, index 0 = the implicit root LOD
    std::vector<ScriptLod> scriptLods;
    std::vector<PoseParam> poseparams;
    std::vector<IkChain> ikchains;       // links resolved to global bones
    std::vector<IkLock> ikautoplaylocks; // chain resolved

    // flex/morph (moved from CompileInput; vanims filled by
    // RemapVertexAnimations)
    std::vector<FlexDesc> flexdescs;
    std::vector<FlexController> flexcontrollers;
    std::vector<FlexRule> flexrules;
    std::vector<FlexKey> flexkeys;
    // global remap list for mstudioflexcontrollerui_t (AddBodyFlexRemaps)
    std::vector<source::ControllerRemap> flexControllerRemaps;
    // bonemorphdriverlist, pruned + resolved by the compile stage
    std::vector<BoneFlexDriver> boneflexdrivers;
    // jigglebonelist, pruned to the bones that survived and resolved to bone
    // indices by MapJiggleBones. Order is the writer's order.
    std::vector<JiggleBone> jigglebones;
    // animconstraintlist, pruned + resolved by MapProceduralBones and then
    // realigned by RemapProceduralBones. Order is the writer's order.
    std::vector<ProceduralBone> proceduralbones;
    // aim-at helpers, pruned + resolved by MapAimAtBones. Writer's order.
    std::vector<AimAtBone> aimatbones;
    // $includemodel names, already "models/"-prefixed. Written as
    // mstudiomodelgroup_t; the sequences themselves are linked at runtime.
    std::vector<std::string> includeModels;

    // $animblocksize settings, copied verbatim from CompileInput - the writer
    // is what acts on them. animblocksize 0 = no .ani, everything stays local.
    int animblocksize = 0;
    bool animblockHighRes = false;
    bool animblockLowRes = false;
    int maxZeroFrames = 3;
    bool zeroFramesHighres = false;
    float minZeroFramePosDelta = 2.0f;
    std::vector<BoneSaveFrame> boneSaveFrames;

    // physics, built by BuildCollisionModel. Empty = no .phy is written.
    std::vector<PhysicsSolid> physSolids;
    // collision hull bounds, applied to hull_min/hull_max by the .mdl writer
    Vector3 physCollideMins{}, physCollideMaxs{};
    bool physCollideBoundsSet = false;
    float physTotalMass = 1.0f;
    std::string physRootName;
    std::string physName;        // .phy filename override, empty = outname
    bool physConcave = false;    // reported in editparams
    bool physNoSelfCollisions = false;
    // ragdoll. Pairs are resolved to solid indices once the solid
    // order is final, so the writer only formats them.
    std::vector<std::pair<int, int>> physCollisionPairs;
    std::vector<std::pair<std::string, std::string>> physJointMerges; // parent,child
    bool physHasAnimatedFriction = false;
    int physAnimFrictionMin = 0;
    int physAnimFrictionMax = 0;
    float physAnimFrictionTimeIn = 0.0f;
    float physAnimFrictionTimeOut = 0.0f;
    float physAnimFrictionTimeHold = 0.0f;
    std::string physCollisionText;

    source::MaterialTable* mats = nullptr;
    std::vector<std::string> cdtextures;
    int numskinfamilies = 1;
    int numskinref = 0;
    // skinref[family][ref], identity unless $texturegroup adds families
    std::vector<std::vector<int16_t>> skinref;

    int FindBone(const char* name) const; // case-insensitive, -1 if absent
};

// model_archetype values (schema decision, 2026-07-16)
enum class Archetype {
    General, // "character" / "general" - normal skeletal model
    Static,  // "static" - $staticprop: bake verts, single "static_prop" bone
    Simple,  // "simple" - $simpleprop: single "prop_root" bone, verts NOT baked
};

// $flexoptimize: Auto splits flexed materials only when the flex cache is over budget.
enum class FlexOptimize { Auto, On, Off };

// Script-level inputs consumed by the compile stage.
struct CompileInput {
    std::string outname;
    Archetype archetype = Archetype::General;
    bool autoCenter = false; // $autocenter
    bool forceWriteVertexData = false; // $forcewritevertexdata
    int fitBoneWeightPoses = lim::kWeightFitPoses; // $fitboneweights [poses]: refit the 3 kept weights; 0 = off
    FlexOptimize flexOptimize = FlexOptimize::Auto; // $flexoptimize auto|on|off
    bool legacySequenceBounds = false; // -legacysequencebounds: skin vertices per frame
    // vtx_archetype: 0 = legacy StripGroup (TF2/L4D2), 1 = full (SFM/CS:GO).
    // int, not bool, to leave room for future .vtx variants.
    int vtxArchetype = 0;
    // $dx80 / -dx80: also write the DirectX 8 .dx80.vtx. Only honored when
    // vtxArchetype == 0 (archetype 1 is Alien Swarm+, which dropped it).
    bool dx80 = false;
    float scale = 1.0f;      // $scale
    Vector3 adjust;          // $origin translation (translatemodel)
    // rotatemodel, pre-converted to stock studiomdl's g_defaultrotation radians:
    // RadianEuler(DEG2RAD(x), DEG2RAD(y), DEG2RAD(z + 90)). (0,0,pi/2) = stock.
    RadianEuler rotation{0, 0, math::kPiF / 2.0f};
    bool rotationSet = false; // script gave rotatemodel (wins over upAxisY)
    bool upAxisY = false;    // from the DMX loader (switches defaultrotation)
    // render_pass: 0 = neither flag, 1 = $opaque (FORCE_OPAQUE),
    // 2 = $mostlyopaque (TRANSLUCENT_TWOPASS)
    int renderPass = 0;
    bool ambientBoost = false; // $ambientboost -> STUDIOHDR_FLAGS_AMBIENT_BOOST
    // $donotcastshadows -> STUDIOHDR_FLAGS_DO_NOT_CAST_SHADOWS
    bool doNotCastShadows = false;
    // $forcephonemecrossfade -> STUDIOHDR_FLAGS_FORCE_PHONEME_CROSSFADE
    bool forcePhonemeCrossfade = false;
    bool noForcedFade = false;       // $noforcedfade -> STUDIOHDR_FLAGS_NO_FORCED_FADE
    bool castTextureShadows = false; // $casttextureshadows -> STUDIOHDR_FLAGS_CAST_TEXTURE_SHADOWS
    // $constantdirectionallight <scale>: sets the flag and the header byte below
    bool constDirLight = false;
    uint8_t constDirLightDot = 0;
    int allowRootLods = 0; // $allowrootlods <count> -> numAllowedRootLODs, 0 = engine default
    bool realignBones = false; // $realignbones: realign every single-child chain
    // IK chain bones aim X at the next link. Off, only an explicit realign edit moves a bone.
    bool realignIkChains = true;
    // $lockbonelengths: pin every bone to its bind-pose local translation, then
    // re-solve each ik chain so its end bone keeps its authored world position
    bool lockBoneLengths = false;
    // $skipboneinbbox: the auto-hitbox bone extents start empty instead of at the bone origin
    bool skipBoneInBBox = false;

    // $modelbudget: per-model ceilings, capped at the pulselimits.h values (a
    // budget above those is rejected at parse time). Bones default to 255 - the
    // last bone a uint8 weight/RLE index can reach - not the 1024 hard cap.
    int budgetBones = 255;
    int budgetMaterials = lim::kMaxSkins;

    // $bbox / $cbox, raw script values - no scale or rotation is applied. Unset leaves the writer's
    // defaults: the hull comes from sequence 0, the view box stays zero.
    Vector3 bbox[2];
    bool bboxSet = false;
    std::vector<source::Source*> bboxMeshes;
    Vector3 cbox[2];
    bool cboxSet = false;

    // $illumposition, the point the engine samples lighting at. Unset leaves it
    // at sequence 0's box center. Like $bbox it takes no $scale. The bone form
    // also emits an attachment; this holds its name, "" = the position is
    // static (the compile stage resolves the name to illumpositionattachment).
    Vector3 illumposition;
    bool illumpositionSet = false;
    std::string illumpositionAttachment;

    // $eyeposition, the point the engine looks from. Unlike $illumposition it
    // IS scaled by $scale, applied in the compile stage.
    Vector3 eyeposition;
    // `autoheight`: Z is an offset from the rounded mean |z| of the eyeballs
    bool eyepositionAutoHeight = false;
    // $maxeyedeflection, pre-converted to the cosine the header stores. 0 = unset, which the engine
    // reads as cos(30).
    float maxEyeDeflection = 0.0f;

    std::vector<Attachment> attachments;   // script order
    // $hboxset / $hbox, script order. Empty = the compile stage generates the
    // one "default" set from the bone-weighted vertex bounds and sets
    // STUDIOHDR_FLAGS_AUTOGENERATED_HITBOX.
    std::vector<HitboxSet> hitboxsets;
    std::vector<std::pair<std::string, int>> hitgroups; // $hgroup bone, group
    // facemarkuplist, in script order (order is significant: eyeballs must
    // register before any eyelid naming them, and it sets the eyeball index)
    std::vector<Eyeball> eyeballs;
    std::vector<Mouth> mouths;
    std::vector<ImportBone> importbones;   // script order
    // bonemarkuplist under "skeleton": $bonemerge + $donotcollapse merged
    std::vector<BoneMarkup> bonemarkups;
    // $alwayscollapse: force-collapse these bones. $donotcollapse wins.
    std::vector<std::string> alwaysCollapse;
    // Lets alwaysCollapse remove a bone $definebone supplies, which otherwise always stays.
    bool alwaysCollapseDefined = false;
    std::vector<std::string> limitRotationBones;
    // $renamebone <from> <to>, script order. Applied to the final bone table at
    // the very end of the compile, so every other command still names the
    // source bone.
    std::vector<std::pair<std::string, std::string>> boneRenames;
    // $hierarchy: reparent a bone once the global bone table exists. An empty
    // parent makes the child a root. keepIfMissing warns on an unknown parent instead of failing.
    struct ForcedHierarchy { std::string child, parent; bool keepIfMissing = false; };
    std::vector<ForcedHierarchy> forcedHierarchy;
    // bonemarkuplist container properties
    BoneCullType boneCullType = BoneCullType::Aggressive; // bone_cull_type
    // $root: the bone motion extraction, $alignto and $angle work from.
    // Unset (or unresolvable) means bone 0.
    std::string primaryRootBone;

    // weightlists (index 0 = the default list, entries from the
    // script start at 1), pose parameters, ik data
    // $defaultweightlist: authored entries for slot 0 (empty = plain all-1s)
    std::vector<WeightList::Entry> defaultWeights;
    std::vector<WeightList> weightlists;
    std::vector<PoseParam> poseparams;
    std::vector<IkChain> ikchains;
    std::vector<IkLock> ikautoplaylocks;

    // flex/morph global tables, fully registered by the loader
    // (auto per-body DMX combination data + top-level morphcontrollerlist /
    // morphrulelist). Compile() moves them into CompiledModel and fills the
    // per-key vanims (RemapVertexAnimations).
    std::vector<FlexDesc> flexdescs;
    std::vector<FlexController> flexcontrollers;
    std::vector<FlexRule> flexrules;
    std::vector<FlexKey> flexkeys;
    std::vector<source::ControllerRemap> flexControllerRemaps;
    // $flexcullmethod, applied by CullFlex() at the end of the compile stage
    FlexCullMethod flexCullMethod = FlexCullMethod::RulesOnly;

    // $animationcullmethod, applied by CullAnimations right after the script build - before the
    // bone pipeline, so a dropped animation cannot keep a bone alive
    AnimCullMethod animCullMethod = AnimCullMethod::Aggressive;

    // $setbindpose <file> <frame> [meshonly] [blockname <clip>]: bake the mesh and
    // rest skeleton. meshonly keeps the source skeleton. Null = unset; frame clamps
    // to the clip. An empty clip name takes the file's first non-BindPose clip.
    source::Source* bindPoseSource = nullptr;
    int bindPoseFrame = 0;
    bool bindPoseMeshOnly = false;
    std::string bindPoseClip;
    // A pose no file holds (.mdlasm Set Bind Pose, Pose mode); bindPoseSource points at it.
    std::unique_ptr<source::Source> bindPoseOwned;

    // Skeleton edits that run on every loaded source (render meshes after their own edits, animations, collision,
    // LOD and pose files) before the bone pipeline, so a bone they remove is gone from the whole compile.
    // `label` names the node a warning comes from. Only the .mdlasm front end fills this.
    struct SourceSkeletonEdit {
        std::vector<source::EditSkeletonOperation> operations;
        std::string label;
    };
    std::vector<SourceSkeletonEdit> sourceSkeletonEdits;
    // $setflex <morph> <strength>: fixed morph amounts baked into the rest mesh,
    // in script order, on top of any $setbindpose. Strength clamps to [0,1];
    // the morph's remaining delta scales by (1 - strength).
    struct FixedFlex {
        std::string name;
        float value = 1.0f;
        int line = 0;
    };
    std::vector<FixedFlex> fixedFlexes;

    // skeleton/bonemorphdriverlist ($boneflexdriver)
    std::vector<BoneFlexDriver> boneflexdrivers;

    // skeleton/jigglebonelist ($jigglebone)
    std::vector<JiggleBone> jigglebones;
    // .mdlasm Jigglebone Chain Optimize nodes, applied after the bind pose bake
    std::vector<JiggleChainScope> jiggleChainScopes;
    // animconstraintlist ($driverbone / VRD quatinterp helpers)
    std::vector<ProceduralBone> proceduralbones;
    // aim-at helpers ($driveraimat / VRD <aimconstraint>)
    std::vector<AimAtBone> aimatbones;

    // physics. physicsshapelist / physicsjointlist /
    // physicsmarkuplist. No shapes = no .phy.
    std::vector<PhysicsShape> physShapes;
    std::vector<PhysicsJoint> physJoints;
    // physicsmarkuplist children
    std::vector<PhysicsMarkup> physMarkups;
    // $physicscollide - emitted in declaration order
    std::vector<PhysicsCollidePair> physCollidePairs;
    PhysicsBuildMode physBuildMode = PhysicsBuildMode::Auto;
    bool physLegacyConcave = false;
    bool physLegacyConcavePerJoint = false;
    bool physConvexHullCountOverride = false;
    // physicsmarkuplist container scalars - the per-body DEFAULTS a child overrides, so they share
    // the child's spelling. Values match stock studiomdl CJointedModel constructor.
    float physMass = 1.0f;
    bool physAutoMass = false;
    Vector3 physMassCenter{};
    bool physMassCenterSet = false;
    std::string physRootBone;
    bool physNoSelfCollisions = false;
    // $assumeworldspace - the collision source's verts are already in model
    // space, so skip the remap onto the compiled skeleton's bind pose.
    bool physAssumeWorldspace = false;
    float physDamping = 0.0f;
    float physRotdamping = 0.0f;
    float physInertia = 1.0f;
    float physDrag = -1.0f;
    float physWeldPosition = 0.0f;
    float physWeldNormal = 0.999f;
    std::string physName;
    // physicsmarkuplist/animatedfriction - ragdoll joint friction ramp
    bool physHasAnimatedFriction = false;
    int physAnimFrictionMin = 0;
    int physAnimFrictionMax = 0;
    float physAnimFrictionTimeIn = 0.0f;
    float physAnimFrictionTimeOut = 0.0f;
    float physAnimFrictionTimeHold = 0.0f;
    std::string physCollisionText;

    // gamedatalist - model-level game data
    std::string surfaceprop;
    std::string keyvalues; // $keyvalues, copied to the studiohdr verbatim
    // $contents, resolved to the flag word by the loader. Starts at CONTENTS_SOLID (0x1) like stock
    // studiomdl's s_nDefaultContents.
    int contents = 1;
    // $jointcontents: bone name -> flag word, also resolved by the loader. Applied once the bone
    // table is final; a bone with no entry of its own inherits the nearest parent that has one,
    // else the model word.
    std::vector<std::pair<std::string, int>> jointContents;
    std::vector<std::pair<std::string, std::string>> jointSurfaceProps;

    // $includemodel, authored in animationlist. Already prefixed "models/".
    std::vector<std::string> includeModels;

    // $cdmaterials / cdmaterialslist. Stored by the front ends but not yet
    // consumed: every DMX texture is relative-path flagged, so SetSkinValues
    // writes the single empty cdtexture entry regardless.
    std::vector<std::string> cdmaterials;

    // $texturegroup: one entry per $set or legacy row after row 0, in script order.
    // Family 0 uses the base materials; each entry lists explicit replacements.
    struct SkinReplace {
        std::string from; // material to replace, as the model already knows it
        std::string to;   // its replacement in this family
    };
    std::vector<std::vector<SkinReplace>> skinFamilies;

    std::vector<std::unique_ptr<source::Source>> sources; // all loaded DMX
    source::MaterialTable mats;

    // $meshsortorder - extension-stripped material names in draw order, applied
    // to meshes within a submodel and to the bodypart array holding them. A
    // material not listed ranks before every listed one.
    std::vector<std::string> meshSortOrder;

    struct InModel {
        std::string name;     // choice name or "blank"
        source::Source* source = nullptr; // null = blank
    };
    struct InBodyPart {
        std::string name;
        std::vector<InModel> models;
    };
    std::vector<InBodyPart> bodyparts;

    // $modelgrouppreset, resolved to value/mask in Compile once the bases exist
    struct InBodyGroupPreset {
        std::string name;
        std::vector<std::pair<std::string, int>> choices; // $modelgroup name -> index
    };
    std::vector<InBodyGroupPreset> bodygrouppresets;

    // $lod / $shadowlod. Compile() prepends the implicit root LOD unless
    // $minlod promotes an authored LOD to the root.
    std::vector<ScriptLod> scriptLods;
    int minLod = 0;
    bool stripLods = false;

    struct InIkRule {
        std::string chain;
        std::string type;      // footstep|touch|attachment|release|unlatch
        std::string touchBone; // IK_SELF target ("" = worldspace)
        std::string attachment;
        float height = 0, floor = 0, radius = 0;
        bool heightSet = false, floorSet = false, radiusSet = false;
        int slot = 0;
        bool slotSet = false;
        int contact = -1;
        int startframe = -1, peakframe = -1, tailframe = -1, endframe = -1;
        bool usesequence = false, usesource = false;
        Vector3 fakeorigin;
        Vector3 fakerotate; // degrees
        bool fakeoriginSet = false, fakerotateSet = false;
        // autosteps <count> <bone>: detect foot contacts and fan out into count
        // footstep rules. type is forced to footstep; the tracked bone is here.
        bool autosteps = false;
        int autostepsCount = 0;
        std::string autostepsBone;
    };
    struct InAnim {
        std::string name; // "@<seq>" when implied
        source::Source* source = nullptr;
        float fps = 30.0f;
        int flags = 0; // STUDIO_DELTA etc.
        bool isDeclare = false;      // $declareanimation slot (STUDIO_OVERRIDE)
        // $bindposeanimation / $bindposesequence: no source file - the clip is
        // the compile's own bind pose, held for the whole frame range.
        bool bindpose = false;
        // ordered command list, script order. Weights/Subtract carry names, resolved in the compile
        // stage.
        struct InCmd {
            enum Kind { Weights, Subtract, Reverse, FixupLoop, Angle, Align, Match,
                MatchBlend, WorldspaceBlend, AppendAnim, BoneDriver,
                Motion, RefMotion, CopyPose, TransformBone, NumFrames,
                IkFixup, LocalHierarchy, Derivative, NoAnim, LinearDelta,
                Compress, CounterRotate, ForceBonePosRot, MatchPosition,
                DiscardChannels } kind = Weights;
            std::string name;   // Weights: weightlist; Subtract/Align/Match: animation
                                // CopyPose: an animation OR a sequence
            int frame = 0;      // Subtract: reference frame
            int numframes = 0;  // NumFrames: the length to clip or pad to
            bool presubtract = false;
            int fixupStart = 0, fixupEnd = 0;
            float angle = 0.0f;
            std::string alignBone; // Align/BoneDriver: "" = the root bone
            int motiontype = 0;    // Align: which components to match
            int srcframe = 0, destframe = 0;
            int driverAxis = 0;    // BoneDriver
            float driverValue = 1.0f;
            bool driverAll = true;
            int driverStart = 0, driverPeak = 0, driverTail = 0, driverEnd = 0;
            int matchPre = 0, matchPost = 0; // MatchBlend
            int motionEndFrame = 0;          // Motion/RefMotion
            bool worldLoops = false;         // WorldspaceBlend
            // CopyPose: srcframe of `name` held across destframe..copyEndFrame,
            // faded over fadeIn/fadeOut frames either side. copyBindPose: the
            // source was the reserved name `bindpose`, so `name` is unused.
            bool copyBindPose = false;
            int copyEndFrame = 0;
            float fadeIn = 0.0f, fadeOut = 0.0f;
            bool copyPos = true, copyRot = true;
            AnimBoneTransform xform; // TransformBone
            InIkRule ikfixup;        // IkFixup
            // LocalHierarchy: bone in `alignBone`, new parent in `name`
            // ("" = worldspace), range in driverStart/Peak/Tail/End (-1 unset)
            float derivativeScale = 1.0f; // Derivative
            bool keepDuration = false;    // NoAnim: keep frames, don't zero
            bool splineDelta = false;     // LinearDelta: ease the baseline
            int compressFrames = 0;       // Compress: frameskip
            // CounterRotate/ForceBonePosRot: bone in `alignBone`. Angle triples
            // are authored degrees (pitch, yaw, roll), converted at apply.
            bool counterHasTarget = false;
            Vector3 counterAngles;
            bool forceDoPos = false, forceDoRot = false, forceRotLocal = false;
            Vector3 forcePos, forceRot;
            std::vector<ChannelDiscard> discards; // DiscardChannels
        };
        std::vector<InCmd> cmds;
        // clip trim (`frame <a> <b>` / `framestart <a>`). endframe -1 = run to
        // the source clip's end; both are clamped to the clip either way.
        int startframe = 0;
        int endframe = -1;
        // `blockname <name>`: which clip inside the source to sample. "" picks
        // the first non-BindPose clip, the way an untagged animation does.
        std::string blockname;
        // per-animation transform, overriding the model-wide one. Consumed by
        // ConvertAnimation exactly like the model defaults are.
        Vector3 adjust;               // `origin x y z`
        bool adjustSet = false;
        RadianEuler rotation;         // `rotate <deg>` / `angles p y r`
        bool rotationSet = false;
        float scale = 1.0f;           // `scale <f>`
        bool ignorescale = false;     // `ignorescale`
        // loop fixups. fudgeloop appends the missing duplicate end frame;
        // looprestart/looprestartpercent rotate the clip so it loops elsewhere.
        bool fudgeloop = false;
        bool noAutoIK = false; // `noautoik`: skip the auto IK_RELEASE pass
        // `ikrule` is an animation option, not a sequence one - a sequence body
        // routes it to blend anim 0 like every other animation token.
        std::vector<InIkRule> ikrules;
        bool nocull = false;   // `nocull`: exempt from $animationcullmethod
        int motiontype = 0;    // motion controls (LX/LY/LZ/LXR/.../LM/LQ)
        float motionrollback = 0.3f; // `motionrollback`, see Anim
        int looprestart = 0;
        float looprestartpercent = 0.0f;
        // demand loading ($animblocksize). `noanimblock` keeps the whole clip
        // in the .mdl; `noanimblockstall` keeps its first numNostallFrames
        // frames there so playback can start before the .ani block arrives.
        bool disableAnimblocks = false;
        bool isFirstSectionLocal = false;
        float numNostallFrames = 0.0f; // 0 = fps * preloadTime
    };
    struct InBlendParam {
        std::string parameter;
        float min = 0, max = 0;
        bool calc = false; // calcblend: min/max are measured, not authored
    };
    struct InAutoLayer {
        std::string sequence;
        int flags = 0; // STUDIO_AL_*
        std::string poseparameter; // when STUDIO_AL_POSE
        float start = 0, peak = 0, tail = 0, end = 0; // frames
    };
    struct InSequence {
        std::string name;
        int animIndex = -1;            // into inAnims (single-anim case)
        std::vector<int> blendAnims;   // multi-anim grid (overrides animIndex)
        int blendwidth = 0;
        int flags = 0;
        bool isDeclare = false;        // $declaresequence slot
        std::string activityname;
        int actweight = 0;
        float fadeintime = 0.2f;
        float fadeouttime = 0.2f;
        std::string weightlist;        // applied to the sequence's animations
        InBlendParam blendparams[2];
        int numblendparams = 0;
        std::vector<InAutoLayer> autolayers;
        std::vector<SeqEvent> events;
        std::vector<SeqAnimTag> animtags;
        std::vector<std::string> activitymodifiers;
        std::string keyvalues;
        int entrynode = 0;
        int exitnode = 0;
        int nodeflags = 0;
        float exitphase = 0.0f;
        std::string posecycle;      // `posecycle <param>`, "" = none
        std::string rootdriverBone; // `rootdriver <bone>`, "" = none
        // calcblend: measure an attachment's movement across the blend grid to
        // derive the pose parameter range, instead of `blend`'s authored one.
        std::string paramattachment[2]; // "" = this axis uses `blend`
        int paramcontrol[2] = {0, 0};   // STUDIO_X/Y/Z/XR/YR/ZR
        std::string paramanim;      // blendref: what "zero" looks like
        std::string paramcompanim;  // blendcomp: base for delta grid anims
        std::string paramcenter;    // blendcenter: the grid's neutral cell
        // `ignorescale` in the sequence body: fans out to every blend anim plus
        // blendref/blendcomp/blendcenter, unlike a named anim's own ignorescale.
        bool ignorescale = false;
        std::vector<IkLock> iklocks;   // chain by name, resolved in LinkIKLocks
    };
    // $sectionframes: animation sectioning thresholds. An animation of at least
    // minSectionFrameLimit frames is split into sectionFrames-long sections.
    int sectionFrames = 30;
    int minSectionFrameLimit = 120;

    // --- $animblocksize: demand-loaded animation (the external .ani) ---------
    // Non-zero moves animation payload out of the .mdl into models/<name>.ani,
    // cut into blocks of roughly this many bytes. Turning it on also switches
    // every animation to the frame-major STUDIO_FRAMEANIM encoding (unless
    // `lowres`) and makes the writer emit per-animation zero frames.
    int animblocksize = 0;
    bool noAnimblockStall = false; // `nostall`
    bool animblockHighRes = false; // `highres`: full float positions
    bool animblockLowRes = false;  // `lowres`: keep the RLE encoding
    int maxZeroFrames = 3;         // `numframes <1..4>`
    bool zeroFramesHighres = false;   // `cachehighres`: Quaternion64 zero frames
    float minZeroFramePosDelta = 2.0f; // `posdelta <f>`
    float preloadTime = 1.0f;          // seconds of nostall frames, when unstated

    // $bonesaveframe: which bones get a zero-frame cache entry. Empty means the
    // writer picks automatically (roots + bones that travel far enough).
    std::vector<BoneSaveFrame> boneSaveFrames;

    // transition graph. Node names are in declaration order, so a sequence's
    // 1-based entrynode/exitnode index this list + 1 (LookupXNode).
    std::vector<std::string> xnodes;
    std::vector<std::pair<int, int>> xnodeskips; // $skiptransition, 1-based ids
    bool multistageGraph = false;                // $calctransitions

    std::vector<InAnim> anims;
    std::vector<InSequence> sequences;

    std::string mdlPath;
};

// The studio name a bodygroup choice gets when the script does not spell one
// out: the render-mesh names it draws, lowercased, joined with '_' (anything
// outside [a-z0-9_-] becomes '_' too). This is what shows up in SFM's model
// list, so both front ends derive it the same way.
std::string ChoiceName(const std::vector<std::string>& meshRefs);

// Run the pipeline. Returns false + err on hard errors (limits, bad references).
// `input` is mutated: with no sequences and no $includemodel a "reference"
// bind-pose sequence is appended, since Source needs one or the other to load.
// path- and extension-stripped name of a material, "" when matID is out of range
std::string MeshSortMaterialName(const CompileInput& in, int matID);
// $meshsortorder rank of a material: its place in the list, -1 when unlisted
int MeshSortRank(const CompileInput& in, int matID);

bool Compile(CompileInput& input, CompiledModel& out, std::string* err);

} // namespace pulse::compile

#endif // PULSEMDL_COMPILE_H
