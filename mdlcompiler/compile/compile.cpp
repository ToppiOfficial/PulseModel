// compile.cpp - runs the compile stage in order. See compile.h.

#include "compile/compile.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "perf.h"
#include "compile/stages.h"

namespace pulse::compile {

using namespace detail;

#define PULSE_TIME_PASS(name) PULSE_PERF("pass", name)

std::string MeshSortMaterialName(const CompileInput& in, int matID) {
    if (matID < 0 || matID >= static_cast<int>(in.mats.materialToTexture.size()))
        return std::string();
    return FileBaseName(in.mats.textures[in.mats.materialToTexture[matID]].name);
}

// $meshsortorder rank: the material's position in the script's list, or -1 for
// one it does not name. Ranks feed stable sorts, so unnamed materials draw
// first and keep their existing relative order.
int MeshSortRank(const CompileInput& in, int matID) {
    const std::string base = MeshSortMaterialName(in, matID);
    if (in.meshSortOrder.empty() || base.empty())
        return -1;
    for (size_t i = 0; i < in.meshSortOrder.size(); i++)
        if (_stricmp(FileBaseName(in.meshSortOrder[i]).c_str(), base.c_str()) == 0)
            return static_cast<int>(i);
    return -1;
}

std::string ChoiceName(const std::vector<std::string>& meshRefs) {
    std::string s;
    for (const std::string& ref : meshRefs) {
        if (!s.empty())
            s += '_';
        for (char ch : ref) {
            const char lc = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            s += (std::isalnum(static_cast<unsigned char>(lc)) || lc == '_' || lc == '-') ? lc : '_';
        }
    }
    return s;
}

int CompiledModel::FindBone(const char* name) const {
    for (size_t i = 0; i < bones.size(); ++i)
        if (_stricmp(bones[i].name.c_str(), name) == 0)
            return static_cast<int>(i);
    return -1;
}

// InIkRule -> IkRule. Shared by `ikrule` and the `ikfixup` command, which bakes the same rule
// instead of shipping it.
bool ConvertIkRule(const CompileInput& input, const CompileInput::InIkRule& ir,
                   const std::string& animName, IkRule& rule, std::string* err) {
    int chainIdx = -1;
    for (size_t c = 0; c < input.ikchains.size(); c++)
        if (_stricmp(input.ikchains[c].name.c_str(), ir.chain.c_str()) == 0)
            chainIdx = static_cast<int>(c);
    if (chainIdx == -1) {
        if (err) *err = "unknown chain \"" + ir.chain + "\" in ikrule (" + animName + ")";
        return false;
    }
    rule.chain = chainIdx;
    rule.slot = ir.slotSet ? ir.slot : chainIdx;
    const IkChain& chain = input.ikchains[chainIdx];

    if (_stricmp(ir.type.c_str(), "footstep") == 0) {
        rule.type = 3; // IK_GROUND
        rule.height = chain.height;
        rule.floor = chain.floor;
        rule.radius = chain.radius;
        if (ir.autosteps) {
            rule.autosteps = true;
            rule.autostepsCount = ir.autostepsCount;
            rule.bonename = ir.autostepsBone; // foot bone the detector tracks
        }
    } else if (_stricmp(ir.type.c_str(), "touch") == 0) {
        rule.type = 1; // IK_SELF
        rule.bonename = ir.touchBone; // "" = worldspace
    } else if (_stricmp(ir.type.c_str(), "attachment") == 0) {
        rule.type = 5; // IK_ATTACHMENT
        rule.attachment = ir.attachment;
    } else if (_stricmp(ir.type.c_str(), "release") == 0) {
        rule.type = 4; // IK_RELEASE
    } else if (_stricmp(ir.type.c_str(), "unlatch") == 0) {
        rule.type = 6; // IK_UNLATCH
    } else {
        if (err) *err = "unknown ikrule type \"" + ir.type + "\" in " + animName;
        return false;
    }

    if (ir.heightSet) rule.height = ir.height;
    if (ir.floorSet) rule.floor = ir.floor;
    if (ir.radiusSet) rule.radius = ir.radius;
    rule.contact = ir.contact;
    rule.start = ir.startframe;
    rule.peak = ir.peakframe;
    rule.tail = ir.tailframe;
    rule.end = ir.endframe;
    rule.usesequence = ir.usesequence;
    rule.usesource = ir.usesource;
    if (ir.fakeoriginSet) {
        rule.pos = ir.fakeorigin;
        rule.bone = -1;
    }
    if (ir.fakerotateSet) {
        // QAngle degrees (pitch,yaw,roll) -> RadianEuler(roll,pitch,yaw)
        RadianEuler rad{ir.fakerotate.z * pm::kDeg2Rad, ir.fakerotate.x * pm::kDeg2Rad,
                        ir.fakerotate.y * pm::kDeg2Rad};
        pm::AngleQuaternion(rad, rule.q);
        rule.bone = -1;
    }
    return true;
}

// Drops leading and repeated separators; the engine joins these names onto
// $cdmaterials and cannot resolve a doubled slash.
static std::string CleanMaterialPath(const std::string& path) {
    std::string clean;
    for (const char ch : path) {
        const bool separator = ch == '/' || ch == '\\';
        const bool afterSeparator = !clean.empty() && (clean.back() == '/' || clean.back() == '\\');
        if (separator && (clean.empty() || afterSeparator))
            continue;
        clean.push_back(ch);
    }
    return clean;
}

bool Compile(CompileInput& input, CompiledModel& out, std::string* err) {
    Ctx ctx;
    ctx.in = &input;
    ctx.out = &out;
    // g_defaultrotation: (0,0,pi/2), or (pi/2,0,pi/2) for Y-up DMX; an
    // explicit rotatemodel from the script wins over the up-axis default.
    if (input.rotationSet)
        ctx.defaultRotation = input.rotation;
    else
        ctx.defaultRotation = input.upAxisY
                                  ? RadianEuler{static_cast<float>(kPiD / 2.0), 0.0f,
                                                static_cast<float>(kPiD / 2.0)}
                                  : RadianEuler{0.0f, 0.0f, static_cast<float>(kPiD / 2.0)};

    out.outname = input.outname;
    out.forceWriteVertexData = input.forceWriteVertexData;
    out.mats = &input.mats;
    // gamedatalist. CompiledModel already defaults surfaceprop to "default";
    // contents arrives resolved to a flag word.
    if (!input.surfaceprop.empty())
        out.surfaceprop = input.surfaceprop;
    out.contents = input.contents;
    out.keyvalues = input.keyvalues;
    out.includeModels = input.includeModels;
    // $animblocksize. `nostall` is folded into the per-animation flag here so
    // the writer only ever reads Anim::isFirstSectionLocal.
    out.animblocksize = input.animblocksize;
    out.animblockHighRes = input.animblockHighRes;
    out.maxZeroFrames = input.maxZeroFrames;
    // Quaternion32 zero frames came with the frame encoding; older engines only read Quaternion64
    out.zeroFramesHighres = input.zeroFramesHighres || !input.animblockHighRes;
    out.minZeroFramePosDelta = input.minZeroFramePosDelta;
    out.boneSaveFrames = input.boneSaveFrames;
    out.bbox[0] = input.bbox[0];
    out.bbox[1] = input.bbox[1];
    out.bboxset = input.bboxSet;
    out.cbox[0] = input.cbox[0];
    out.cbox[1] = input.cbox[1];
    out.cboxset = input.cboxSet;

    // render_pass: 1 = $opaque, 2 = $mostlyopaque, 0 = neither
    if (input.renderPass == 1)
        out.gflags |= STUDIOHDR_FLAGS_FORCE_OPAQUE;
    else if (input.renderPass == 2)
        out.gflags |= STUDIOHDR_FLAGS_TRANSLUCENT_TWOPASS;
    if (input.ambientBoost)
        out.gflags |= STUDIOHDR_FLAGS_AMBIENT_BOOST;
    if (input.doNotCastShadows)
        out.gflags |= STUDIOHDR_FLAGS_DO_NOT_CAST_SHADOWS;
    if (input.forcePhonemeCrossfade)
        out.gflags |= STUDIOHDR_FLAGS_FORCE_PHONEME_CROSSFADE;
    if (input.noForcedFade)
        out.gflags |= STUDIOHDR_FLAGS_NO_FORCED_FADE;
    if (input.castTextureShadows)
        out.gflags |= STUDIOHDR_FLAGS_CAST_TEXTURE_SHADOWS;
    if (input.constDirLight) {
        out.gflags |= STUDIOHDR_FLAGS_CONSTANT_DIRECTIONAL_LIGHT_DOT;
        out.constDirectionalLightDot = input.constDirLightDot;
    }
    out.numAllowedRootLods = static_cast<uint8_t>(input.allowRootLods);
    if (input.archetype == Archetype::Static)
        out.gflags |= STUDIOHDR_FLAGS_STATIC_PROP;

    // attachments come from the script; the compile passes mutate them in place
    const bool addPlacementOrigin =
        input.autoCenter && input.archetype == Archetype::Static &&
        std::none_of(input.attachments.begin(), input.attachments.end(),
                     [](const Attachment& a) {
                         return _stricmp(a.name.c_str(), "placementOrigin") == 0;
                     });
    if (input.attachments.size() + static_cast<size_t>(addPlacementOrigin) >
        static_cast<size_t>(lim::kMaxAttachments)) {
        if (err) *err = "too many attachments";
        return false;
    }
    out.attachments = input.attachments;

    // flex tables were fully registered by the loader; RemapVertexAnimations
    // fills the per-key vanims below
    out.flexdescs = std::move(input.flexdescs);
    out.flexcontrollers = std::move(input.flexcontrollers);
    out.flexrules = std::move(input.flexrules);
    out.flexkeys = std::move(input.flexkeys);
    out.flexControllerRemaps = std::move(input.flexControllerRemaps);
    out.boneflexdrivers = std::move(input.boneflexdrivers);
    out.jigglebones = std::move(input.jigglebones);
    out.proceduralbones = std::move(input.proceduralbones);
    out.aimatbones = std::move(input.aimatbones);

    // Source needs either one sequence or an $includemodel for a model to load
    // at all, so a script with neither gets the bind pose synthesized as
    // sequence "reference" - exactly what `$bindposesequence reference` builds.
    if (input.sequences.empty() && input.includeModels.empty()) {
        CompileInput::InAnim a;
        a.name = "@reference";
        a.bindpose = true;
        a.endframe = 0; // one frame
        CompileInput::InSequence s;
        s.name = "reference";
        s.animIndex = static_cast<int>(input.anims.size());
        input.anims.push_back(std::move(a));
        input.sequences.push_back(std::move(s));
    }

    // ---- build models/bodyparts + anims/sequences from the script input ----
    int bodypartBase = 1;
    for (const auto& bp : input.bodyparts) {
        BodyPart part;
        part.name = bp.name;
        part.base = bodypartBase;
        bodypartBase *= static_cast<int>(bp.models.size() ? bp.models.size() : 1);
        for (const auto& im : bp.models) {
            Model model;
            model.name = im.source ? im.name : "blank";
            model.source = im.source;
            if (im.source)
                im.source->isActiveModel = true;
            part.modelIndices.push_back(static_cast<int>(out.models.size()));
            out.models.push_back(std::move(model));
        }
        out.bodyparts.push_back(std::move(part));
    }

    // $modelgrouppreset -> baked mixed-radix value/mask
    for (const auto& ip : input.bodygrouppresets) {
        BodyGroupPreset preset;
        preset.name = ip.name;
        for (const auto& ch : ip.choices) {
            const BodyPart* bp = nullptr;
            int matches = 0;
            for (const BodyPart& b : out.bodyparts)
                if (b.name == ch.first) {
                    bp = &b;
                    matches++;
                }
            if (!bp) {
                if (err)
                    *err = "$modelgrouppreset \"" + ip.name + "\": no $modelgroup named \"" +
                           ch.first + "\"";
                return false;
            }
            if (matches > 1) {
                if (err)
                    *err = "$modelgrouppreset \"" + ip.name + "\": \"" + ch.first +
                           "\" names more than one body part";
                return false;
            }
            const int nummodels = static_cast<int>(bp->modelIndices.size());
            if (ch.second < 0 || ch.second >= nummodels) {
                if (err)
                    *err = "$modelgrouppreset \"" + ip.name + "\": choice " +
                           std::to_string(ch.second) + " is out of range for $modelgroup \"" +
                           ch.first + "\" (" + std::to_string(nummodels) + " choices)";
                return false;
            }
            const int cur = (preset.value / bp->base) % nummodels;
            preset.value = preset.value - cur * bp->base + ch.second * bp->base;
            const int curMask = (preset.mask / bp->base) % nummodels;
            preset.mask = preset.mask - curMask * bp->base + bp->base;
        }
        out.bodygrouppresets.push_back(std::move(preset));
    }

    out.mouths = input.mouths;

    for (const auto& ia : input.anims) {
        Anim a;
        a.name = ia.name;
        a.src = ia.source;
        a.fps = ia.fps;
        a.flags = ia.flags;
        a.scale = ia.scale;
        a.ignorescale = ia.ignorescale;
        a.fudgeloop = ia.fudgeloop;
        a.noAutoIK = ia.noAutoIK;
        a.nocull = ia.nocull;
        a.motiontype = ia.motiontype;
        a.motionrollback = ia.motionrollback;
        a.looprestart = ia.looprestart;
        a.looprestartpercent = ia.looprestartpercent;
        a.disableAnimblocks = ia.disableAnimblocks;
        a.isFirstSectionLocal = ia.isFirstSectionLocal;
        a.numNostallFrames = ia.numNostallFrames;
        a.adjust = ia.adjustSet ? ia.adjust : input.adjust;
        a.rotation = ctx.defaultRotation; // non-delta animations get reoriented
        if (ia.flags & STUDIO_DELTA)
            a.rotation = RadianEuler{0, 0, 0};
        // an explicit `rotate`/`angles` wins over both defaults
        if (ia.rotationSet)
            a.rotation = ia.rotation;
        a.isOverride = ia.isDeclare;
        a.isBindPose = ia.bindpose;

        if (ia.isDeclare) {
            // $declareanimation: empty STUDIO_OVERRIDE slot, no source
            a.startframe = 0;
            a.endframe = 0;
            a.numframes = 0;
            a.fps = 0;
            out.anims.push_back(std::move(a));
            continue;
        }

        // frame range: the script's `frame`/`framestart` trim, else the whole
        // source clip. Both ends clamp to the clip below (ParseAnimationToken).
        a.startframe = ia.startframe;
        a.endframe = (ia.endframe >= 0) ? ia.endframe : lim::kMaxAnimFrames - 1;
        if (ia.source && !ia.source->anims.empty()) {
            src::SourceAnim* clip = nullptr;
            if (!ia.blockname.empty()) {
                // `blockname`: an explicitly named clip, and an unknown name is
                // fatal rather than silently falling back
                for (auto& sa : ia.source->anims)
                    if (_stricmp(sa.name.c_str(), ia.blockname.c_str()) == 0) {
                        clip = &sa;
                        break;
                    }
                if (!clip) {
                    if (err)
                        *err = "unknown blockname \"" + ia.blockname + "\" in " + a.name;
                    return false;
                }
            } else {
                // first non-BindPose animation
                for (auto& sa : ia.source->anims)
                    if (_stricmp(sa.name.c_str(), "BindPose") != 0) { clip = &sa; break; }
                if (!clip) clip = &ia.source->anims[0];
            }
            a.animationname = clip->name;
            if (a.startframe < clip->startframe) a.startframe = clip->startframe;
            if (a.endframe > clip->endframe) a.endframe = clip->endframe;
        } else {
            a.animationname.clear();
        }
        if (a.endframe < a.startframe) {
            if (err) *err = "end frame before start frame in " + a.name;
            return false;
        }
        a.numframes = a.endframe - a.startframe + 1;
        out.anims.push_back(std::move(a));
    }

    // StudioMDL resolves animations first, then a sequence's first blend.
    const auto lookupAnimation = [&](const std::string& name) -> int {
        for (size_t n = 0; n < out.anims.size(); n++)
            if (_stricmp(out.anims[n].name.c_str(), name.c_str()) == 0)
                return static_cast<int>(n);
        for (const auto& seq : input.sequences) {
            if (_stricmp(seq.name.c_str(), name.c_str()) != 0)
                continue;
            const int ref = seq.blendAnims.empty() ? seq.animIndex : seq.blendAnims[0];
            return ref >= 0 && ref < static_cast<int>(out.anims.size()) ? ref : -1;
        }
        return -1;
    };

    // per-anim commands, in script order (studiomdl ParseCmdlistToken order).
    // Weightlist and subtract targets resolve by name now that all anims exist.
    using InCmd = CompileInput::InAnim::InCmd;
    for (size_t i = 0; i < input.anims.size(); i++) {
        const auto& ia = input.anims[i];
        Anim& a = out.anims[i];
        for (const InCmd& ic : ia.cmds) {
            AnimCmd cmd;
            switch (ic.kind) {
            case InCmd::Weights: {
                int wl = -1;
                for (size_t w = 0; w < input.weightlists.size(); w++)
                    if (_stricmp(input.weightlists[w].name.c_str(), ic.name.c_str()) == 0)
                        wl = static_cast<int>(w) + 1; // +1: resolved list 0 = default
                if (wl == -1) {
                    if (err) *err = "unknown weightlist \"" + ic.name + "\" in " + a.name;
                    return false;
                }
                cmd.kind = AnimCmd::Weights;
                cmd.weightlistIndex = wl;
                break;
            }
            case InCmd::Subtract: {
                const int ref = lookupAnimation(ic.name);
                if (ref == -1) {
                    if (err) *err = "unknown subtract animation \"" + ic.name + "\" in " + a.name;
                    return false;
                }
                cmd.kind = AnimCmd::Subtract;
                cmd.subtractAnim = ref;
                cmd.subtractFrame = ic.frame;
                cmd.subtractFlags = ic.presubtract ? 0 : STUDIO_POST;
                break;
            }
            case InCmd::Reverse:
                cmd.kind = AnimCmd::Reverse;
                break;
            case InCmd::IkFixup:
                cmd.kind = AnimCmd::IkFixup;
                if (!ConvertIkRule(input, ic.ikfixup, a.name, cmd.ikfixup, err))
                    return false;
                break;
            case InCmd::LocalHierarchy:
                cmd.kind = AnimCmd::LocalHierarchy;
                cmd.alignBone = ic.alignBone;
                cmd.parentBone = ic.name;
                cmd.driverStart = ic.driverStart;
                cmd.driverPeak = ic.driverPeak;
                cmd.driverTail = ic.driverTail;
                cmd.driverEnd = ic.driverEnd;
                break;
            case InCmd::NumFrames:
                cmd.kind = AnimCmd::NumFrames;
                cmd.numframes = ic.numframes;
                break;
            case InCmd::TransformBone:
                cmd.kind = AnimCmd::TransformBone;
                cmd.xform = ic.xform;
                break;
            case InCmd::MatchPosition:
                cmd.kind = AnimCmd::MatchPosition;
                cmd.alignBone = ic.alignBone;
                cmd.motiontype = ic.motiontype;
                break;
            case InCmd::DiscardChannels:
                cmd.kind = AnimCmd::DiscardChannels;
                cmd.discards = ic.discards;
                break;
            case InCmd::FixupLoop:
                cmd.kind = AnimCmd::FixupLoop;
                cmd.fixupStart = ic.fixupStart;
                cmd.fixupEnd = ic.fixupEnd;
                break;
            case InCmd::Angle:
                cmd.kind = AnimCmd::Angle;
                cmd.angle = ic.angle;
                break;
            case InCmd::BoneDriver:
                cmd.kind = AnimCmd::BoneDriver;
                cmd.alignBone = ic.alignBone;
                cmd.driverAxis = ic.driverAxis;
                cmd.driverValue = ic.driverValue;
                cmd.driverAll = ic.driverAll;
                cmd.driverStart = ic.driverStart;
                cmd.driverPeak = ic.driverPeak;
                cmd.driverTail = ic.driverTail;
                cmd.driverEnd = ic.driverEnd;
                break;
            case InCmd::Motion:
                cmd.kind = AnimCmd::Motion;
                cmd.motiontype = ic.motiontype;
                cmd.motionEndFrame = ic.motionEndFrame;
                cmd.motionToEnd = ic.motionToEnd;
                cmd.motionRollback = ic.motionRollback;
                cmd.srcframe = ic.srcframe;
                break;
            case InCmd::CopyPose: {
                // bindpose uses the skeleton directly, without a source clip.
                int ref = -1;
                if (!ic.copyBindPose) {
                    ref = lookupAnimation(ic.name);
                    if (ref < 0 || ref >= static_cast<int>(out.anims.size())) {
                        if (err) *err = "unknown copypose animation or sequence \"" +
                                        ic.name + "\" in " + a.name;
                        return false;
                    }
                }
                // copypose reads the source clip as it stands when this clip
                // is processed, and clips process in declaration order - so a
                // source declared later is copied before its own commands ran.
                // A bindpose clip is filled before any of that, so it is exempt.
                if (ref > static_cast<int>(i) && !out.anims[ref].isBindPose)
                    pulse::diag::Warnf("copypose \"%s\" in %s: source is declared after "
                                "this animation, so its own commands have not run yet - "
                                "move it above to copy the finished clip\n",
                                ic.name.c_str(), a.name.c_str());
                cmd.kind = AnimCmd::CopyPose;
                cmd.copyBindPose = ic.copyBindPose;
                cmd.refAnim = ref;
                cmd.srcframe = ic.srcframe;
                cmd.destframe = ic.destframe;
                cmd.copyEndFrame = ic.copyEndFrame;
                cmd.fadeIn = ic.fadeIn;
                cmd.fadeOut = ic.fadeOut;
                cmd.copyPos = ic.copyPos;
                cmd.copyRot = ic.copyRot;
                break;
            }
            case InCmd::Derivative:
                cmd.kind = AnimCmd::Derivative;
                cmd.derivativeScale = ic.derivativeScale;
                break;
            case InCmd::NoAnim:
                cmd.kind = AnimCmd::NoAnim;
                cmd.keepDuration = ic.keepDuration;
                break;
            case InCmd::LinearDelta:
                cmd.kind = AnimCmd::LinearDelta;
                cmd.splineDelta = ic.splineDelta;
                break;
            case InCmd::Compress:
                cmd.kind = AnimCmd::Compress;
                cmd.compressFrames = ic.compressFrames;
                break;
            case InCmd::CounterRotate:
                cmd.kind = AnimCmd::CounterRotate;
                cmd.alignBone = ic.alignBone;
                cmd.counterHasTarget = ic.counterHasTarget;
                cmd.counterAngles = ic.counterAngles;
                break;
            case InCmd::ForceBonePosRot:
                cmd.kind = AnimCmd::ForceBonePosRot;
                cmd.alignBone = ic.alignBone;
                cmd.forceDoPos = ic.forceDoPos;
                cmd.forceDoRot = ic.forceDoRot;
                cmd.forceRotLocal = ic.forceRotLocal;
                cmd.forcePos = ic.forcePos;
                cmd.forceRot = ic.forceRot;
                break;
            case InCmd::RefMotion:
            case InCmd::AppendAnim:
            case InCmd::WorldspaceBlend:
            case InCmd::MatchBlend:
            case InCmd::Align:
            case InCmd::Match: {
                const int ref = lookupAnimation(ic.name);
                if (ref == -1) {
                    if (err) *err = "unknown reference animation \"" + ic.name +
                                    "\" in " + a.name;
                    return false;
                }
                cmd.kind = (ic.kind == InCmd::Align)        ? AnimCmd::Align
                           : (ic.kind == InCmd::Match)      ? AnimCmd::Match
                           : (ic.kind == InCmd::MatchBlend) ? AnimCmd::MatchBlend
                           : (ic.kind == InCmd::WorldspaceBlend)
                               ? AnimCmd::WorldspaceBlend
                           : (ic.kind == InCmd::RefMotion) ? AnimCmd::RefMotion
                                                           : AnimCmd::AppendAnim;
                cmd.matchPre = ic.matchPre;
                cmd.matchPost = ic.matchPost;
                cmd.worldLoops = ic.worldLoops;
                cmd.motiontype = ic.motiontype;
                cmd.motionEndFrame = ic.motionEndFrame;
                cmd.srcframe = ic.srcframe;
                cmd.refAnim = ref;
                cmd.alignBone = ic.alignBone;
                cmd.motiontype = ic.motiontype;
                cmd.srcframe = ic.srcframe;
                cmd.destframe = ic.destframe;
                break;
            }
            }
            a.cmds.push_back(cmd);
        }

        // ik rules -> rule protos. `ikrule` is an animation option, so a sequence body's rules
        // already landed on its blend anim 0 (and its implied grid anims) by the time we get here.
        for (const auto& ir : ia.ikrules) {
            IkRule rule;
            if (!ConvertIkRule(input, ir, a.name, rule, err))
                return false;
            a.ikrules.push_back(std::move(rule));
        }

        // transformbone is pinned to run immediately after the last copypose,
        // wherever the two were written: a copypose overwrites whole frames, so
        // an offset left ahead of it would just be wiped. Everything else keeps
        // its authored position, so commands written after the copypose still
        // see the offset. With no copypose on the clip nothing moves.
        int lastCopy = -1;
        bool anyXform = false;
        for (size_t n = 0; n < a.cmds.size(); n++) {
            if (a.cmds[n].kind == AnimCmd::CopyPose)
                lastCopy = static_cast<int>(n);
            else if (a.cmds[n].kind == AnimCmd::TransformBone)
                anyXform = true;
        }
        if (lastCopy >= 0 && anyXform) {
            std::vector<AnimCmd> rest, xforms;
            for (size_t n = 0; n < a.cmds.size(); n++) {
                if (a.cmds[n].kind == AnimCmd::TransformBone) {
                    xforms.push_back(a.cmds[n]);
                    if (static_cast<int>(n) < lastCopy)
                        lastCopy--; // the anchor slides down as we lift one out
                } else {
                    rest.push_back(a.cmds[n]);
                }
            }
            rest.insert(rest.begin() + (lastCopy + 1), xforms.begin(), xforms.end());
            a.cmds = std::move(rest);
        }
    }

    // pose parameters exist before sequences reference them ($poseparameter
    // parses before $sequence; blend params auto-create missing ones)
    out.poseparams = input.poseparams;

    for (const auto& is : input.sequences) {
        // ProcessCmdSequence: a sequence whose name matches a
        // DECLARED animation is skipped entirely (the anim marks doesOverride)
        bool skip = false;
        for (Anim& a : out.anims) {
            if (a.isOverride && _stricmp(a.name.c_str(), is.name.c_str()) == 0) {
                a.doesOverride = true;
                skip = true;
                break;
            }
        }
        if (skip)
            continue;

        Sequence seq;
        seq.name = is.name;
        seq.flags = is.flags;
        seq.activityname = is.activityname;
        seq.actweight = is.actweight;
        seq.fadeintime = is.fadeintime;
        seq.fadeouttime = is.fadeouttime;
        seq.exitphase = is.exitphase;
        seq.rootdriverBone = is.rootdriverBone;
        seq.events = is.events;
        seq.animtags = is.animtags;
        seq.activitymodifiers = is.activitymodifiers;
        seq.keyvalues = is.keyvalues;
        seq.entrynode = is.entrynode;
        seq.exitnode = is.exitnode;
        seq.nodeflags = is.nodeflags;

        if (is.isDeclare) {
            // $declaresequence: empty STUDIO_OVERRIDE slot. stock studiomdl only memsets + names it
            // - NONE of the ProcessCmdSequence defaults apply: activity 0 (not -1), paramindex 0
            // (not -1), fades 0 (not 0.2), groupsize 0x0.
            seq.groupsize[0] = 0;
            seq.groupsize[1] = 0;
            seq.numblends = 0;
            seq.activity = 0;
            seq.actweight = 0;
            seq.paramindex[0] = 0;
            seq.paramindex[1] = 0;
            seq.fadeintime = 0;
            seq.fadeouttime = 0;
            out.sequences.push_back(std::move(seq));
            continue;
        }

        // blend grid (ProcessSequence)
        std::vector<int> grid = is.blendAnims;
        if (grid.empty())
            grid.push_back(is.animIndex);
        seq.numblends = static_cast<int>(grid.size());

        // sequence-level weightlist applies to blend anim 0 then is copied to
        // the implied grid anims (QC ParseAnimationToken fallthrough +
        // CopyAnimationSettings)
        if (!is.weightlist.empty() && grid[0] >= 0) {
            int wl = -1;
            for (size_t w = 0; w < input.weightlists.size(); w++)
                if (_stricmp(input.weightlists[w].name.c_str(), is.weightlist.c_str()) == 0)
                    wl = static_cast<int>(w) + 1;
            if (wl == -1) {
                if (err) *err = "unknown weightlist \"" + is.weightlist + "\" in " + seq.name;
                return false;
            }
            AnimCmd cmd;
            cmd.kind = AnimCmd::Weights;
            cmd.weightlistIndex = wl;
            out.anims[grid[0]].cmds.insert(out.anims[grid[0]].cmds.begin(), cmd);
            for (size_t g = 1; g < grid.size(); g++) {
                // only implied anims copy settings from anim[0]
                if (grid[g] >= 0 && out.anims[grid[g]].name.size() > 0 &&
                    out.anims[grid[g]].name[0] == '@')
                    out.anims[grid[g]].cmds = out.anims[grid[0]].cmds;
            }
        }

        if (seq.numblends > 1) {
            if (is.blendwidth > 0) {
                seq.groupsize[0] = is.blendwidth;
                if (seq.numblends % is.blendwidth != 0) {
                    if (err) *err = "sequence \"" + seq.name +
                                    "\": blends not a multiple of blendwidth";
                    return false;
                }
                seq.groupsize[1] = seq.numblends / is.blendwidth;
            } else if (seq.numblends < 4) {
                seq.groupsize[0] = seq.numblends;
                seq.groupsize[1] = 1;
            } else {
                int side = static_cast<int>(sqrt(static_cast<double>(seq.numblends)));
                if (side * side != seq.numblends) {
                    if (err) *err = "sequence \"" + seq.name +
                                    "\" has non-square blend grid, needs blendwidth";
                    return false;
                }
                seq.groupsize[0] = side;
                seq.groupsize[1] = side;
            }
        }

        // grid placement panim[i%g0][i/g0] serializes back to animIndices[i]
        seq.animIndices = grid;
        for (int g : grid)
            if (g >= 0)
                seq.flags |= out.anims[g].flags;

        // blend parameters -> pose parameter slots
        for (int bp = 0; bp < is.numblendparams; bp++) {
            const auto& p = is.blendparams[bp];
            int idx = -1;
            for (size_t n = 0; n < out.poseparams.size(); n++)
                if (_stricmp(out.poseparams[n].name.c_str(), p.parameter.c_str()) == 0)
                    idx = static_cast<int>(n);
            if (idx == -1) {
                // LookupPoseParameter auto-creates
                PoseParam pp;
                pp.name = p.parameter;
                idx = static_cast<int>(out.poseparams.size());
                out.poseparams.push_back(std::move(pp));
            }
            int slot = (seq.paramindex[0] != -1) ? 1 : 0;
            seq.paramindex[slot] = idx;
            seq.paramstart[slot] = p.min;
            seq.paramend[slot] = p.max;
            // widen the pose parameter's range
            PoseParam& pose = out.poseparams[idx];
            float lo = p.min < p.max ? p.min : p.max;
            float hi = p.min > p.max ? p.min : p.max;
            if (lo < pose.min) pose.min = lo;
            if (hi > pose.max) pose.max = hi;
        }

        // calcblend: resolve the attachment + reference animations by name. The
        // pose range itself is measured later, in CalcPoseParameters.
        for (int bp = 0; bp < 2; bp++) {
            if (is.paramattachment[bp].empty())
                continue;
            int att = -1;
            for (size_t n = 0; n < out.attachments.size(); n++)
                if (_stricmp(out.attachments[n].name.c_str(),
                             is.paramattachment[bp].c_str()) == 0)
                    att = static_cast<int>(n);
            if (att == -1) {
                if (err) *err = "unknown calcblend attachment \"" +
                                is.paramattachment[bp] + "\" in " + seq.name;
                return false;
            }
            seq.paramattachment[bp] = att;
            seq.paramcontrol[bp] = is.paramcontrol[bp];
        }
        {
            struct Ref { const std::string& name; int& out; const char* what; };
            const Ref refs[] = {{is.paramanim, seq.paramanim, "blendref"},
                                {is.paramcompanim, seq.paramcompanim, "blendcomp"},
                                {is.paramcenter, seq.paramcenter, "blendcenter"}};
            for (const Ref& r : refs) {
                if (r.name.empty())
                    continue;
                const int idx = lookupAnimation(r.name);
                if (idx == -1) {
                    if (err) *err = std::string("unknown ") + r.what + " animation \"" +
                                    r.name + "\" in " + seq.name;
                    return false;
                }
                r.out = idx;
            }
        }

        // sequence-body `ignorescale`: apply to every blend anim plus
        // blendref/blendcomp/blendcenter, ahead of ProcessAnimations reading it.
        if (is.ignorescale) {
            for (int g : grid)
                if (g >= 0) out.anims[g].ignorescale = true;
            for (int idx : {seq.paramanim, seq.paramcompanim, seq.paramcenter})
                if (idx >= 0) out.anims[idx].ignorescale = true;
        }

        // posecycle: same LookupPoseParameter auto-create, no range widening
        if (!is.posecycle.empty()) {
            int idx = -1;
            for (size_t n = 0; n < out.poseparams.size(); n++)
                if (_stricmp(out.poseparams[n].name.c_str(), is.posecycle.c_str()) == 0)
                    idx = static_cast<int>(n);
            if (idx == -1) {
                PoseParam pp;
                pp.name = is.posecycle;
                idx = static_cast<int>(out.poseparams.size());
                out.poseparams.push_back(std::move(pp));
            }
            seq.cycleposeindex = idx;
        }

        // autolayers (resolved by FindAutolayers after all sequences exist)
        for (const auto& ial : is.autolayers) {
            AutoLayer al;
            al.name = ial.sequence;
            al.flags = ial.flags;
            al.start = ial.start;
            al.peak = ial.peak;
            al.tail = ial.tail;
            al.end = ial.end;
            if (al.flags & 0x4000 /*STUDIO_AL_POSE*/) {
                int idx = -1;
                for (size_t n = 0; n < out.poseparams.size(); n++)
                    if (_stricmp(out.poseparams[n].name.c_str(),
                                 ial.poseparameter.c_str()) == 0)
                        idx = static_cast<int>(n);
                if (idx == -1) {
                    PoseParam pp;
                    pp.name = ial.poseparameter;
                    idx = static_cast<int>(out.poseparams.size());
                    out.poseparams.push_back(std::move(pp));
                }
                al.pose = idx;
            }
            seq.autolayers.push_back(std::move(al));
        }

        // sequence iklocks (chains resolved in LinkIKLocks)
        seq.iklocks = is.iklocks;

        out.sequences.push_back(std::move(seq));
    }

    // $animationcullmethod: every animation index is resolved now, so the cull can renumber them.
    // Must precede TagUsedBones/CollapseBones - a culled animation is not allowed to keep a bone
    // alive.
    { PULSE_TIME_PASS("CullAnimations"); CullAnimations(ctx); }

    // ---- LODs ----
    // This has to happen before the bone pipeline so that a replacemodel or
    // decimated source is bone-remapped along with everything else.
    size_t regularLods = input.scriptLods.size();
    if (regularLods && input.scriptLods.back().IsShadow())
        regularLods--;
    if (input.minLod > static_cast<int>(regularLods)) {
        if (err) *err = "$minlod selects LOD " + std::to_string(input.minLod) +
                        ", but only LODs 0 through " + std::to_string(regularLods) +
                        " are available";
        return false;
    }
    if (input.minLod == 0) {
        out.scriptLods.assign(1, ScriptLod{});
        out.scriptLods.insert(out.scriptLods.end(), input.scriptLods.begin(),
                              input.scriptLods.end());
    } else {
        out.scriptLods.assign(input.scriptLods.begin() + input.minLod - 1,
                              input.scriptLods.end());
        out.scriptLods.front().switchValue = 0.0f;
    }
    if (out.scriptLods.size() > static_cast<size_t>(lim::kMaxNumLods)) {
        if (err) *err = "too many LODs";
        return false;
    }
    if (out.scriptLods.back().IsShadow()) {
        out.gflags |= STUDIOHDR_FLAGS_HASSHADOWLOD;
        if (out.scriptLods.back().useShadowLodMaterials)
            out.gflags |= STUDIOHDR_FLAGS_USE_SHADOWLOD_MATERIALS;
    }
    // .mdlasm Remove Components name materials by file base name; one no model wears is refused.
    for (size_t lodID = 0; lodID < out.scriptLods.size(); ++lodID) {
        for (const std::string& name : out.scriptLods[lodID].removedMaterials) {
            const std::string base = FileBaseName(name);
            const bool worn = std::any_of(input.mats.textures.begin(), input.mats.textures.end(),
                [&](const auto& texture) { return _stricmp(FileBaseName(texture.name).c_str(), base.c_str()) == 0; });
            if (worn)
                continue;
            const std::string label = out.scriptLods[lodID].IsShadow() ? "Shadow LOD" : "LOD " + std::to_string(lodID);
            if (err) *err = label + ": removes material \"" + name + "\", which no mesh wears";
            return false;
        }
    }
    { PULSE_TIME_PASS("LoadLodSources"); LoadLodSources(ctx); }

    // Before the bind pose bake and the bone pipeline, so $alwayscollapse and the cull see the edited skeleton.
    {
        PULSE_TIME_PASS("ApplySourceSkeletonEdits");
        if (!ApplySourceSkeletonEdits(ctx, err))
            return false;
    }

    // Eyeballs take the edited skeleton's bones and frames. Before the bind pose bake, so an eye
    // follows its bone into the baked pose.
    if (!SetupEyeballs(ctx, err))
        return false;

    // bone pipeline (RemapBones) ---- $setbindpose / $setflex bake into the rest mesh first, so an
    // archetype that collapses the skeleton collapses the already-posed geometry
    {
        PULSE_TIME_PASS("ApplyBindPoseBake");
        if (!ApplyBindPoseBake(ctx, err))
            return false;
    }
    {
        PULSE_TIME_PASS("GrowSoftChains");
        if (!GrowSoftChains(ctx, err))
            return false;
    }
    {
        PULSE_TIME_PASS("OptimizeJiggleChains");
        if (!OptimizeJiggleChains(ctx, err))
            return false;
    }

    // archetype passes run next
    if (input.autoCenter && input.archetype != Archetype::Static)
        std::fprintf(stderr,
                     "warning: ignoring $autocenter; it is only supported on $staticprop models\n");
    if (input.archetype == Archetype::Static) {
        MakeStaticProp(ctx);
        // the skeleton is now a single "static_prop" bone, so anything keyed to
        // the original bones is meaningless and would only keep extra bones
        // alive through the collapse
        out.jigglebones.clear();
        out.proceduralbones.clear();
        out.aimatbones.clear();
        // anims were truncated to the single BindPose anim. Sequences pointing at dropped anims
        // write blend index 0.
        for (Sequence& seq : out.sequences)
            for (int& ai : seq.animIndices)
                if (ai >= 1)
                    ai = 0;
    } else if (input.archetype == Archetype::Simple) {
        MakeSimpleProp(ctx);
    }

    // driver pruning must precede TagUsedBones: a driver dropped for naming an unknown morph
    // controller must not keep its bone alive.
    PruneFlexDriverBones(ctx);

    { PULSE_TIME_PASS("TagUsedBones"); TagUsedBones(ctx); }
    {
        PULSE_TIME_PASS("BuildGlobalBonetable");
        if (!BuildGlobalBonetable(ctx, err))
            return false;
    }

    // NOTE: CollapseBones needs anims list for BoneHasAnimation - built above.
    { PULSE_TIME_PASS("CollapseBones"); CollapseBones(ctx); }

    { PULSE_TIME_PASS("RebuildLocalPose"); RebuildLocalPose(ctx); }
    if (!GhostJiggleHelpers(ctx, err))
        return false;
    if (!ChainProceduralBones(ctx, err))
        return false;

    // $modelbudget bones is the final count after collapse and chaining, not a mid-process
    // ceiling - check it against what those passes left behind.
    if (out.bones.size() > static_cast<size_t>(input.budgetBones)) {
        if (err)
            *err = "too many bones (" + std::to_string(out.bones.size()) + ", max " +
                   std::to_string(input.budgetBones) + ")";
        return false;
    }

    { PULSE_TIME_PASS("MapSources"); MapSources(ctx); }

    // bone morph driver names -> global bone indices
    MapFlexDriverBonesToGlobalBoneTable(ctx);

    // jigglebone names -> global bone indices, tagging BONE_ALWAYS_PROCEDURAL.
    // Must precede CompressAnimations, which skips procedural bones.
    MapJiggleBones(ctx);

    // animconstraint helper/driver names -> global bone indices, same tagging. Folds the bind pose
    // into the authored deltas, so it must run BEFORE RealignBones - the bind pose it reads is the
    // pre-realign one the script authored against.
    if (!MapProceduralBones(ctx, err))
        return false;

    // aim-at helpers, same tagging pass. Needs the attachments, which the
    // loader filled in script order, to pick attachment-vs-bone targeting.
    if (!MapAimAtBones(ctx, err))
        return false;

    // ik chains/locks link against the final bone table BEFORE RealignBones
    if (!LinkIKChains(ctx, err))
        return false;
    if (!LinkIKLocks(ctx, err))
        return false;

    { PULSE_TIME_PASS("RealignBones"); // unconditional; rebuilds boneToPose + srcRealign
      if (!RealignBones(ctx, err)) return false; }
    WarnSoftChainAxes(ctx);

    // Push the animconstraint triggers/poses through the realign. stock studiomdl defers this to a
    // later stage, but nothing between there and here touches srcRealign/boneToPose/parent, so the
    // earliest correct point is straight after the realign that produced them.
    if (!RemapProceduralBones(ctx, err))
        return false;
    FitSmartBlends(ctx);

    // per-bone contents, now that the bone table is final
    ApplyJointContents(ctx);
    ApplyJointSurfaceProps(ctx);

    // ---- geometry ----
    // LOD collapse options expand against the final bone table, and the
    // resulting replacebone chains are flattened before any vertex is remapped
    ExpandLodBoneCollapses(ctx);
    FixupReplacedBones(ctx);

    if (input.warnAuthoring)
        WarnBoneWeights(ctx);
    { PULSE_TIME_PASS("RemapVertices"); RemapVertices(ctx); }
    if (!input.bboxMeshes.empty()) {
        out.bbox[0] = out.bbox[1] = input.bboxMeshes.front()->globalVertices.front().position;
        for (const src::Source* mesh : input.bboxMeshes) {
            for (const src::SrcVertex& vertex : mesh->globalVertices) {
                const Vector3& p = vertex.position;
                out.bbox[0] = {std::min(out.bbox[0].x, p.x), std::min(out.bbox[0].y, p.y),
                               std::min(out.bbox[0].z, p.z)};
                out.bbox[1] = {std::max(out.bbox[1].x, p.x), std::max(out.bbox[1].y, p.y),
                               std::max(out.bbox[1].z, p.z)};
            }
        }
        out.bboxset = true;
    }
    BalanceGlobalBoneWeights(ctx);
    { PULSE_TIME_PASS("UnifyLods"); UnifyLods(ctx); }

    // ---- animation ----
    { PULSE_TIME_PASS("RemapAnimations");
      if (!RemapAnimations(ctx, err)) return false; }

    std::vector<WeightList> weightlists;
    BuildAnimationWeights(ctx, weightlists);
    { PULSE_TIME_PASS("ProcessAnimations");
      if (!ProcessAnimations(ctx, weightlists, err)) return false; }

    if (!LimitBoneRotations(ctx, err))
        return false;

    // auto kneeDir for chains without an authored knee
    LimitIKChainLength(ctx);

    // morph deltas -> model vertices (after
    // limitIKChainLength/MakeTransitions, before FindAutolayers)
    { PULSE_TIME_PASS("RemapVertexAnimations");
      if (!RemapVertexAnimations(ctx, err)) return false; }

    // autolayer sequence resolution
    if (!FindAutolayers(ctx, err))
        return false;

    // $attachment vertex selectors resolve against the finished vertex pools, then link attachments
    if (!GenerateVertexAveragedAttachments(ctx, err))
        return false;
    if (!LinkAttachments(ctx, err))
        return false;
    WarnAimAtTargetOrder(ctx);

    // $lockbonelengths, immediately before the rules like stock studiomdl
    { PULSE_TIME_PASS("LockBoneLengths");
      LockBoneLengths(ctx); }

    // ik rules -> error curves -> compressed streams
    if (!ProcessIKRules(ctx, err))
        return false;
    CompressIKErrors(ctx);

    // Physics runs once the animations are final, since a single-body hull is posed by the first
    // one, and before BuildOutputMeshes renumbers the vertex pool.
    { PULSE_TIME_PASS("BuildCollisionModel");
      if (!BuildCollisionModel(ctx, err)) return false; }

    // pose parameter keys, including calcblend's measured ranges
    if (!CalcPoseParameters(ctx, err))
        return false;

    // ReLinkAttachments' eyeball tail + mouth links, then the missing-lid fallback - stock
    // studiomdl order is ReLinkAttachments, CheckEyeballSetup, SetupHitBoxes.
    ReLinkEyeballs(ctx);
    if (!LinkMouths(ctx, err))
        return false;
    CheckEyeballSetup(ctx);

    // $flexcullmethod: prune the flex tables now that the vanims are built and the eyeball/mouth
    // flexdescs are resolved.
    { PULSE_TIME_PASS("CullFlex"); CullFlex(ctx); }

    // Freeze the writers' mesh list, splitting any material too big for a
    // uint16 mesh-relative vertex id. Runs last of the geometry passes because
    // it renumbers the vertex pool, and every pass that reads a vertex BY INDEX
    // (RemapVertexAnimations, GenerateVertexAveragedAttachments, CullFlex) has
    // to have had its say first. What follows only ever takes min/max over all
    // vertices, which duplication cannot change.
    { PULSE_TIME_PASS("BuildOutputMeshes"); BuildOutputMeshes(ctx); }

    { PULSE_TIME_PASS("SetupHitBoxes"); if (!SetupHitBoxes(ctx, err)) return false; }
    { PULSE_TIME_PASS("CompressAnimations"); CompressAnimations(ctx); }
    ResolveAnimBlockPolicy(ctx);
    { PULSE_TIME_PASS("CalcSequenceBoundingBoxes"); CalcSequenceBoundingBoxes(ctx); }

    // MakeTransitions: the "next node on the way from i to
    // j" table. Direct transitions first, then - only with $calctransitions -
    // repeated passes that route through an intermediate node, then the
    // $skiptransition pairs are cleared so those go direct instead.
    if (!input.xnodes.empty()) {
        const int n = static_cast<int>(input.xnodes.size());
        out.xnodenames = input.xnodes;
        out.xnode.assign(static_cast<size_t>(n) * n, 0);
        auto at = [&out, n](int i, int j) -> uint8_t& {
            return out.xnode[static_cast<size_t>(i) * n + j];
        };
        for (const Sequence& seq : out.sequences) {
            if (seq.entrynode == seq.exitnode || seq.entrynode == 0 || seq.exitnode == 0)
                continue;
            at(seq.entrynode - 1, seq.exitnode - 1) = static_cast<uint8_t>(seq.exitnode);
            if (seq.nodeflags)
                at(seq.exitnode - 1, seq.entrynode - 1) = static_cast<uint8_t>(seq.entrynode);
        }

        // stock studiomdl marks a freshly routed hop negative so it cannot be chained again inside
        // the same pass, then takes abs between passes
        bool hit = input.multistageGraph;
        std::vector<int> pass(static_cast<size_t>(n) * n, 0);
        while (hit) {
            hit = false;
            for (size_t idx = 0; idx < pass.size(); idx++)
                pass[idx] = at(static_cast<int>(idx) / n, static_cast<int>(idx) % n);
            for (int i = 0; i < n; i++) {
                for (int j = 0; j < n; j++) {
                    if (i == j || pass[static_cast<size_t>(i) * n + j] != 0)
                        continue;
                    for (int k = 0; k < n; k++) {
                        if (pass[static_cast<size_t>(k) * n + j] > 0 &&
                            pass[static_cast<size_t>(i) * n + k] > 0) {
                            pass[static_cast<size_t>(i) * n + j] =
                                -pass[static_cast<size_t>(i) * n + k];
                            hit = true;
                            break;
                        }
                    }
                }
            }
            for (size_t idx = 0; idx < pass.size(); idx++)
                out.xnode[idx] = static_cast<uint8_t>(std::abs(pass[idx]));
        }

        for (const auto& skip : input.xnodeskips)
            at(skip.first - 1, skip.second - 1) = 0;
    }

    // rootdriver: resolve against the final bone table
    for (Sequence& seq : out.sequences) {
        if (seq.rootdriverBone.empty())
            continue;
        const int bone = FindGlobalBone(out, seq.rootdriverBone);
        if (bone == -1) {
            if (err) *err = "unable to find bone " + seq.rootdriverBone +
                            " for rootdriver in " + seq.name;
            return false;
        }
        seq.rootDriverBone = bone;
    }

    // event frames become a cycle fraction of blend anim 0 at write time, so an out-of-range frame
    // is fatal. Checked here against the same numframes the writer divides by.
    for (const Sequence& seq : out.sequences) {
        if (seq.events.empty() || seq.animIndices.empty() || seq.animIndices[0] < 0)
            continue;
        const int lastframe = out.anims[seq.animIndices[0]].numframes - 1;
        for (const SeqEvent& ev : seq.events) {
            if (ev.frame <= lastframe || (lastframe == 0 && ev.frame == 0))
                continue;
            if (err)
                *err = "sequence \"" + seq.name + "\": event \"" + ev.name +
                       "\" frame " + std::to_string(ev.frame) + " is out of range (" +
                       std::to_string(lastframe) + " is the last frame)";
            return false;
        }
    }

    // SetIlluminationPosition: sequence 0's box center, unless the
    // script pinned it with $illumposition
    if (input.illumpositionSet) {
        out.illumposition = input.illumposition;
        for (size_t a = 0; !input.illumpositionAttachment.empty() &&
                           a < out.attachments.size(); a++) {
            if (_stricmp(out.attachments[a].name.c_str(),
                         input.illumpositionAttachment.c_str()) == 0) {
                out.illumpositionattachment = static_cast<int>(a) + 1;
                break;
            }
        }
    } else if (!out.sequences.empty()) {
        out.illumposition = {(out.sequences[0].bmin.x + out.sequences[0].bmax.x) * 0.5f,
                             (out.sequences[0].bmin.y + out.sequences[0].bmax.y) * 0.5f,
                             (out.sequences[0].bmin.z + out.sequences[0].bmax.z) * 0.5f};
    }

    // $eyeposition takes the $scale $illumposition does not
    out.eyeposition = {input.eyeposition.x * input.scale,
                       input.eyeposition.y * input.scale,
                       input.eyeposition.z * input.scale};

    // autoheight: rounded mean |z| of the eyeballs, with the authored Z as an
    // offset on top of it
    if (input.eyepositionAutoHeight) {
        if (ctx.eyeAbsZCount == 0) {
            if (err) *err = "$eyeposition autoheight needs at least one $eyeball";
            return false;
        }
        out.eyeposition.z += std::round(ctx.eyeAbsZSum / ctx.eyeAbsZCount);
    } else if (ctx.eyeAbsZCount > 0 && out.eyeposition.x == 0.0f &&
               out.eyeposition.y == 0.0f && out.eyeposition.z == 0.0f) {
        // an unset $eyeposition is indistinguishable from "0 0 0" on disk, and
        // on a face model that puts the engine's eye point at the origin
        pulse::diag::Warnf("model has eyeballs but $eyeposition is 0 0 0 - the "
                    "engine eye point sits at the model origin. Use "
                    "\"$eyeposition 0 0 0 autoheight\" to derive it.\n");
    }
    out.maxEyeDeflection = input.maxEyeDeflection;

    // SetSkinValues + cdtextures is the material search-path list: 1. every $cdmaterials path,
    // slash-fixed with a trailing separator; 2. if ANY texture is relative-path flagged (all DMX
    // textures are), a single empty "prepend" entry - so a relative texture resolves against its
    // own stored path. This is why the DMX suite writes exactly [""]; 3. only when neither of the
    // above produced an entry (a pure-SMD model with no $cdmaterials) derive a "models/<outname>/"
    // path.
    //
    // (3) is stock studiomdl's else branch; its primary branch derives from where the SCRIPT sits
    // on disk and is deliberately not ported.
    for (const std::string& cd : input.cdmaterials) {
        std::string p = cd;
        for (char& ch : p)
            if (ch == '\\') ch = '/';
        if (!p.empty() && p.back() != '/')
            p.push_back('/');
        out.cdtextures.push_back(p);
    }
    bool anyRelative = false;
    for (const auto& tex : input.mats.textures)
        if (tex.relative) { anyRelative = true; break; }
    if (anyRelative)
        out.cdtextures.push_back("");
    if (out.cdtextures.empty())
        out.cdtextures.push_back("models/" + out.outname + "/");

    // $texturegroup skin families, resolved before the row width is taken: a
    // replacement the model does not already use appends a texture, and that
    // texture has to be a material to be nameable in the skin table at all.
    auto findBaseTexture = [&](const std::string& name) {
        for (size_t i = 0; i < input.mats.textures.size(); ++i)
            if (input.mats.textures[i].material >= 0 &&
                MaterialNameMatches(input.mats.textures[i].name, name))
                return static_cast<int>(i);
        return -1;
    };

    // Base materials no mesh uses are registered ahead of every replacement, the order studiomdl
    // gives them. Their bare names resolve through $cdmaterials.
    if (input.keepUnusedSkinMaterials)
        for (const auto& family : input.skinFamilies)
            for (const CompileInput::SkinReplace& r : family) {
                if (findBaseTexture(r.from) >= 0) continue;

                const int tex = input.mats.LookupTexture(r.from.c_str(), false);
                if (input.mats.textures[tex].material < 0)
                    pulse::diag::Warnf("$texturegroup: no mesh uses material \"%s\", it only stays "
                                       "in the skin table\n", r.from.c_str());
                input.mats.UseTextureAsMaterial(tex);
            }

    std::vector<std::vector<std::pair<int, int>>> families; // material -> material
    for (size_t f = 0; f < input.skinFamilies.size(); ++f) {
        std::vector<std::pair<int, int>> pairs;
        for (const CompileInput::SkinReplace& r : input.skinFamilies[f]) {
            int base = findBaseTexture(r.from);
            if (base < 0 && input.keepUnusedSkinMaterials)
                base = input.mats.LookupTexture(r.from.c_str(), false);
            if (base < 0) {
                if (err)
                    *err = "$texturegroup: set " + std::to_string(f + 1) +
                           " replaces \"" + r.from + "\", which is not a material of "
                           "this model";
                return false;
            }

            // the replacement inherits the relative-path flag of what it
            // replaces, so both resolve against the same cdmaterials rule
            const int from = input.mats.textures[base].material;
            const int tex = input.mats.LookupTexture(r.to.c_str(), input.mats.textures[base].relative);
            pairs.emplace_back(from, input.mats.UseTextureAsMaterial(tex));
        }
        families.push_back(std::move(pairs));
    }

    auto findReplacementMaterial = [&](const std::string& name)
        -> const src::MaterialTable::Texture* {
        for (const auto& tex : input.mats.textures)
            if (tex.material >= 0 && _stricmp(tex.name.c_str(), name.c_str()) == 0)
                return &tex;
        for (const auto& tex : input.mats.textures)
            if (tex.material >= 0 && MaterialNameMatches(tex.name, name))
                return &tex;
        return nullptr;
    };
    for (ScriptLod& lod : out.scriptLods) {
        std::vector<std::string> claimedMaterials;
        for (LodReplacement& r : lod.materialReplacements) {
            if (const auto* tex = findReplacementMaterial(r.src))
                r.src = tex->name;
            if (const auto* tex = findReplacementMaterial(r.dst))
                r.dst = tex->name;
            claimedMaterials.push_back(r.src);
        }
        for (const LodReplacement& rule : lod.materialSubstringReplacements) {
            const auto* destination = findReplacementMaterial(rule.dst);
            if (!destination) {
                if (err)
                    *err = "replacematerialsubstring: unknown destination material \"" + rule.dst + "\"";
                return false;
            }
            for (const auto& tex : input.mats.textures) {
                if (tex.material < 0 || !ContainsNoCase(FileBaseName(tex.name), rule.src))
                    continue;
                const bool alreadyReplaced = std::any_of(
                    claimedMaterials.begin(), claimedMaterials.end(),
                    [&](const std::string& name) {
                        return _stricmp(name.c_str(), tex.name.c_str()) == 0;
                    });
                if (alreadyReplaced)
                    continue;
                claimedMaterials.push_back(tex.name);
                if (_stricmp(tex.name.c_str(), destination->name.c_str()) != 0)
                    lod.materialReplacements.push_back({tex.name, destination->name});
            }
        }
    }

    // CullUnusedMaterials: a material no writable mesh names -
    // its faces were all filtered away, or it only ever belonged to a source
    // that is not drawn - would still take a texture-table row. Drop it and
    // compact the table. What is reachable only through the skin table
    // ($texturegroup) or by $lod replacematerial owns no faces by nature, so it
    // is kept. Runs after the families above because those APPEND materials.
    {
        src::MaterialTable& mats = input.mats;
        const int numPreCull = static_cast<int>(mats.materialToTexture.size());
        std::vector<bool> used(numPreCull, false);
        auto markUsed = [&used, numPreCull](int material) {
            if (material >= 0 && material < numPreCull)
                used[material] = true;
        };

        // every mesh that can be written names its material through meshindex
        for (const Model& model : out.models) {
            if (model.source)
                for (int i = 0; i < model.source->nummeshes; i++)
                    markUsed(model.source->meshindex[i]);
            for (const src::Source* pLod : model.lodSources) {
                if (!pLod)
                    continue;
                for (int i = 0; i < pLod->nummeshes; i++)
                    markUsed(pLod->meshindex[i]);
            }
        }
        // $texturegroup: both ends of every replacement, including family 0's
        for (const auto& pairs : families)
            for (const auto& p : pairs) {
                markUsed(p.first);
                markUsed(p.second);
            }
        // $lod replacematerial names its source by material id in the .vtx
        // replacement list - same exact-name lookup writevtx does
        for (const ScriptLod& lod : out.scriptLods) {
            for (const LodReplacement& r : lod.materialReplacements) {
                for (const auto& tex : mats.textures) {
                    if (_stricmp(tex.name.c_str(), r.src.c_str()) == 0) {
                        markUsed(tex.material);
                        break;
                    }
                }
            }
        }

        std::vector<int> remap(numPreCull, -1);
        int newCount = 0;
        for (int i = 0; i < numPreCull; i++) {
            const int tex = mats.materialToTexture[i];
            if (!used[i]) {
                mats.textures[tex].material = -1;
                std::printf("Culling unused material \"%s\"\n", mats.textures[tex].name.c_str());
                continue;
            }
            remap[i] = newCount;
            mats.materialToTexture[newCount] = tex;
            mats.textures[tex].material = newCount;
            newCount++;
        }
        if (newCount < numPreCull) {
            mats.materialToTexture.resize(newCount);
            std::printf("Culled %d unused material(s).\n", numPreCull - newCount);
            // mesh material ids and the still-unwritten family pairs are
            // pre-cull indices; move them onto the compacted table
            for (Model& model : out.models)
                for (OutMesh& om : model.outMeshes)
                    if (om.material >= 0 && om.material < numPreCull)
                        om.material = remap[om.material];
            for (auto& pairs : families)
                for (auto& p : pairs) {
                    p.first = remap[p.first];
                    p.second = remap[p.second];
                }
        }
    }

    // Every material path as it ships, whichever command produced it. A $lod
    // source is cleaned too so the .vtx exact-name lookup still finds its texture.
    {
        std::unordered_set<std::string> reported;
        auto cleanPath = [&reported](std::string& path, bool report) {
            const std::string clean = CleanMaterialPath(path);
            if (report && clean != path && reported.insert(path).second)
                pulse::diag::Warnf("material path \"%s\" has stray slashes, using \"%s\"\n",
                                   path.c_str(), clean.c_str());
            path = clean;
        };
        auto cleanName = [&](std::string& name, bool report) {
            cleanPath(name, report);
            const bool noFileName = name.empty() || name.back() == '/' || name.back() == '\\';
            if (report && noFileName && reported.insert(name).second)
                pulse::diag::Warnf("material \"%s\" has no file name\n", name.c_str());
        };

        for (auto& tex : input.mats.textures)
            cleanName(tex.name, tex.material >= 0);
        for (std::string& cd : out.cdtextures)
            cleanPath(cd, true);
        for (ScriptLod& lod : out.scriptLods) {
            for (LodReplacement& r : lod.materialReplacements) {
                cleanName(r.src, false);
                cleanName(r.dst, true);
            }
        }
    }

    // the row is one entry per MATERIAL, and every family starts as the identity so an unlisted
    // material keeps its own.
    const int nummaterials = static_cast<int>(input.mats.materialToTexture.size());
    if (nummaterials > input.budgetMaterials) {
        if (err)
            *err = "too many materials (" + std::to_string(nummaterials) + ", max " +
                   std::to_string(input.budgetMaterials) + ")";
        return false;
    }
    out.numskinref = nummaterials;
    out.numskinfamilies = 1 + static_cast<int>(families.size());
    out.skinref.assign(out.numskinfamilies, std::vector<int16_t>(nummaterials));
    for (auto& row : out.skinref)
        for (int j = 0; j < nummaterials; j++)
            row[j] = static_cast<int16_t>(j);
    for (size_t f = 0; f < families.size(); ++f)
        for (const auto& p : families[f])
            out.skinref[f + 1][p.first] = static_cast<int16_t>(p.second);

    // $renamebone, last of everything: the bone name plus every string still
    // resolved by name at write time - $bonesaveframe, and the .phy text tail
    // (solid, parent, rootname, jointmerge).
    for (const auto& rename : input.boneRenames) {
        const int b = out.FindBone(rename.first.c_str());
        if (b == -1) {
            pulse::diag::Warnf("$renamebone \"%s\" - no such bone (collapsed?)\n",
                        rename.first.c_str());
            continue;
        }
        if (out.FindBone(rename.second.c_str()) != -1) {
            if (err)
                *err = "$renamebone: \"" + rename.second + "\" is already a bone of "
                       "this model";
            return false;
        }
        auto swap = [&rename](std::string& s) {
            if (_stricmp(s.c_str(), rename.first.c_str()) == 0)
                s = rename.second;
        };
        swap(out.bones[b].name);
        for (BoneSaveFrame& bsf : out.boneSaveFrames)
            swap(bsf.name);
        for (PhysicsSolid& s : out.physSolids) {
            swap(s.name);
            swap(s.parent);
        }
        swap(out.physRootName);
        for (auto& merge : out.physJointMerges) {
            swap(merge.first);
            swap(merge.second);
        }
    }

    return true;
}

} // namespace pulse::compile
