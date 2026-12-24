// compilesettings.h - the script-level settings of bones, animations, sequences and physics, as data. The compile
// stage's own types are in mdlcompiler/compile/compile.h.

#ifndef PULSE_COMPILESETTINGS_H
#define PULSE_COMPILESETTINGS_H

#include <string>
#include <vector>

#include "math/math.h"

namespace pulse::compile {

using math::RadianEuler;
using math::Vector3;

struct BoneRealignEdit {
    Vector3 origin{}, angles{};
    bool hasOrigin = false, hasAngles = false;
    bool worldAxes = false, absolute = false;
    bool ignoreAnimation = false;
    bool affectChildren = false;
    int line = 0;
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

// sequence iklock / $ikautoplaylock
struct IkLock {
    std::string name; // chain name until resolved
    int chain = -1;
    float flPosWeight = 0;
    float flLocalQWeight = 0;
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

// How a `PhysicsShapeFromFile` maps its source's skinning onto the model.
enum class PhysicsImportType {
    Skinned = 0,   // keep the source's own joints - the mesh is already rigged
    ToOneBone = 1, // reskin every part onto parent_bone, whatever it was rigged to
    OneBoneOnly = 2, // keep only the geometry on parent_bone, discard the rest
};

// model_archetype values (schema decision, 2026-07-16)
enum class Archetype {
    General, // "character" / "general" - normal skeletal model
    Static,  // "static" - $staticprop: bake verts, single "static_prop" bone
    Simple,  // "simple" - $simpleprop: single "prop_root" bone, verts NOT baked
};

// One `ikrule` as written. Names are resolved in the compile stage.
struct IkRuleInput {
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

// One command of an $animation, run in script order. Names are resolved in the compile stage.
struct AnimCmdInput {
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
    // Motion: up to the end of the clip instead, `motionRollback` seconds earlier on one that does not loop
    bool motionToEnd = false;
    float motionRollback = 0.3f;
    bool worldLoops = false;         // WorldspaceBlend
    // CopyPose: srcframe of `name` held across destframe..copyEndFrame,
    // faded over fadeIn/fadeOut frames either side. copyBindPose: the
    // source was the reserved name `bindpose`, so `name` is unused.
    bool copyBindPose = false;
    int copyEndFrame = 0;
    float fadeIn = 0.0f, fadeOut = 0.0f;
    bool copyPos = true, copyRot = true;
    AnimBoneTransform xform; // TransformBone
    IkRuleInput ikfixup;     // IkFixup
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

} // namespace pulse::compile

#endif // PULSE_COMPILESETTINGS_H
