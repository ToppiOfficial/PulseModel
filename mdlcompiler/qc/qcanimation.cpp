// qcanimation.cpp - $animation, its options, and the script-wide animation defaults.

#include "qc/qccommands.h"

#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "script/studioflags.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// ---------------------------------------------------------------------------
// $animation / $sequence
//
// Unlike the other commands, these two keep studiomdl's exact authoring
// shape: $animation declares a named clip, $sequence
// references clips by name - or names a file inline, loaded as an implied
// "@<seq>" animation - and carries the playback options. Every option that maps
// to a field the compile backend already consumes is wired up; a real studiomdl
// option with no backend yet is a hard error that names itself, so a script
// never silently loses behavior. The unsupported options are staged follow-on
// work, not permanent gaps.
// ---------------------------------------------------------------------------

// ACT_* activity shorthand ("ACT_IDLE 1"), matched without a case-sensitive
// prefix compare so it stays portable off MSVC.
bool HasActPrefix(const std::string& o) {
    return o.size() >= 4 && (o[0] == 'A' || o[0] == 'a') &&
           (o[1] == 'C' || o[1] == 'c') && (o[2] == 'T' || o[2] == 't') &&
           o[3] == '_';
}

static const char* UnsupportedAnimOption(const std::string& o) {
    if (_stricmp(o.c_str(), "if") == 0)
        return "use $if / $switch instead";
    return nullptr;
}
static bool ParseIkRule(QcReader& c, const Token& cmd, std::vector<cm::CompileInput::InIkRule>& out);

// Reads the x/y/z tokens after an origin/angles word as STUDIO_X|Y|Z bits (1, 2, 4).
// Tokens may be combined (xy) or separate; all three when none are written.
static int ReadAxisBits(QcReader& c) {
    int bits = 0;
    while (!c.AtCommand() && !c.Cur().quoted) {
        int word = 0;
        for (char ch : c.Cur().text) {
            const int bit = (ch == 'x' || ch == 'X')   ? 1
                            : (ch == 'y' || ch == 'Y') ? 2
                            : (ch == 'z' || ch == 'Z') ? 4
                                                       : 0;
            if (!bit) {
                word = 0;
                break;
            }
            word |= bit;
        }
        if (!word)
            break;
        bits |= word;
        c.pos++;
        c.MarkOption();
    }
    return bits ? bits : 7;
}

// Apply one animation-option token to `a` (studiomdl ParseAnimationToken, the
// backend-supported subset). The option keyword must already be consumed - `t`
// is that token; any arguments are read from the stream here. Returns:
//    1 - consumed as an option
//    0 - not an animation option (caller treats it as a filename / seq ref)
//   -1 - error, c.err set (includes a known-but-unsupported option)
int ApplyAnimOption(QcReader& c, const Token& t, cm::CompileInput::InAnim& a) {
    if (t.quoted)
        return 0; // a quoted token is always a filename
    const std::string& o = t.text;

    if (_stricmp(o.c_str(), "fps") == 0) {
        if (!c.WantFloat("a frame rate", t, a.fps))
            return -1;
        if (a.fps <= 0.0f) {
            c.Fail(t.line, "fps must be > 0");
            return -1;
        }
        return 1;
    }
    if (_stricmp(o.c_str(), "loop") == 0) { a.flags |= kStudioLooping; return 1; }
    if (_stricmp(o.c_str(), "snap") == 0) { a.flags |= kStudioSnap; return 1; }
    if (_stricmp(o.c_str(), "reverse") == 0) {
        a.cmds.push_back({cm::CompileInput::InAnim::InCmd::Reverse});
        return 1;
    }
    if (_stricmp(o.c_str(), "post") == 0) { a.flags |= kStudioPost; return 1; }
    if (_stricmp(o.c_str(), "noforceloop") == 0) {
        a.flags |= kStudioNoForceLoop;
        return 1;
    }
    if (_stricmp(o.c_str(), "ignorescale") == 0) { a.ignorescale = true; return 1; }
    // noautoik/autoik: the compile stage auto-adds an IK_RELEASE rule for every
    // chain this animation moves but never references; noautoik opts out.
    if (_stricmp(o.c_str(), "ikrule") == 0) return ParseIkRule(c, t, a.ikrules) ? 1 : -1;
    // ikfixup: same syntax as ikrule, but the correction is baked into this
    // clip's keyframes here instead of shipped as engine-side error deltas.
    if (_stricmp(o.c_str(), "ikfixup") == 0) {
        std::vector<cm::CompileInput::InIkRule> one;
        if (!ParseIkRule(c, t, one))
            return -1;
        // autosteps fans one rule into N; the single-rule bake path cannot
        // express that. Use ikrule autosteps for the runtime rule instead.
        if (one[0].autosteps) {
            c.Fail(t.line, "ikfixup: autosteps is not supported here - use ikrule autosteps");
            return -1;
        }
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::IkFixup;
        cmd.ikfixup = std::move(one[0]);
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // localhierarchy <bone> <parent> [range <start> <peak> <tail> <end>]:
    // reparent <bone> to <parent> ("" = worldspace) over that frame range
    if (_stricmp(o.c_str(), "localhierarchy") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::LocalHierarchy;
        if (!c.Want("a bone name", t, cmd.alignBone) ||
            !c.Want("a parent bone name", t, cmd.name))
            return -1;
        cmd.driverStart = cmd.driverPeak = cmd.driverTail = cmd.driverEnd = -1;
        if (!c.AtCommand() && !c.Cur().quoted &&
            _stricmp(c.Cur().text.c_str(), "range") == 0) {
            c.Next();
            c.MarkOption();
            if (!c.WantFrame("a start frame", t, cmd.driverStart) ||
                !c.WantFrame("a peak frame", t, cmd.driverPeak) ||
                !c.WantFrame("a tail frame", t, cmd.driverTail) ||
                !c.WantFrame("an end frame", t, cmd.driverEnd))
                return -1;
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // derivative <scale>: replace each frame with its scaled delta from the
    // previous one.
    if (_stricmp(o.c_str(), "derivative") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Derivative;
        if (!c.WantFloat("a derivative scale", t, cmd.derivativeScale))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // noanimation collapses to one zeroed delta frame; noanim_keepduration sets
    // the same delta flags but keeps the frame count and bone data.
    if (_stricmp(o.c_str(), "noanimation") == 0 ||
        _stricmp(o.c_str(), "noanim_keepduration") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::NoAnim;
        cmd.keepDuration = _stricmp(o.c_str(), "noanim_keepduration") == 0;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // lineardelta subtracts a straight frame0->last baseline; splinedelta eases
    // that baseline with 3s^2-2s^3.
    if (_stricmp(o.c_str(), "lineardelta") == 0 ||
        _stricmp(o.c_str(), "splinedelta") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::LinearDelta;
        cmd.splineDelta = _stricmp(o.c_str(), "splinedelta") == 0;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // compress <frames>: downsample, keeping frame 0 then every Nth frame.
    if (_stricmp(o.c_str(), "compress") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Compress;
        if (!c.WantInt("a frame skip", t, cmd.compressFrames))
            return -1;
        if (cmd.compressFrames < 1) {
            c.Fail(t.line, "compress frames must be >= 1");
            return -1;
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // counterrotate <bone>: strip the bone's world rotation (target from the
    // default pose). counterrotateto <p> <y> <r> <bone>: explicit target.
    if (_stricmp(o.c_str(), "counterrotate") == 0 ||
        _stricmp(o.c_str(), "counterrotateto") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::CounterRotate;
        if (_stricmp(o.c_str(), "counterrotateto") == 0) {
            cmd.counterHasTarget = true;
            if (!c.WantFloat("a pitch", t, cmd.counterAngles.x) ||
                !c.WantFloat("a yaw", t, cmd.counterAngles.y) ||
                !c.WantFloat("a roll", t, cmd.counterAngles.z))
                return -1;
        }
        if (!c.Want("a bone name", t, cmd.alignBone))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // forceboneposrot <bone> [origin x y z] [angles x y z [local]]: overwrite a
    // bone's local pos and/or rotation every frame. Angles are world-space unless
    // `local` is given or the bone is rootless.
    if (_stricmp(o.c_str(), "forceboneposrot") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::ForceBonePosRot;
        if (!c.Want("a bone name", t, cmd.alignBone))
            return -1;
        if (!c.AtCommand() && !c.Cur().quoted &&
            IsOriginWord(c.Cur().text)) {
            c.Next();
            c.MarkOption();
            cmd.forceDoPos = true;
            if (!c.WantFloat("pos x", t, cmd.forcePos.x) ||
                !c.WantFloat("pos y", t, cmd.forcePos.y) ||
                !c.WantFloat("pos z", t, cmd.forcePos.z))
                return -1;
        }
        if (!c.AtCommand() && !c.Cur().quoted &&
            IsAnglesWord(c.Cur().text)) {
            c.Next();
            c.MarkOption();
            cmd.forceDoRot = true;
            if (!c.WantFloat("rot x", t, cmd.forceRot.x) ||
                !c.WantFloat("rot y", t, cmd.forceRot.y) ||
                !c.WantFloat("rot z", t, cmd.forceRot.z))
                return -1;
            if (!c.AtCommand() && !c.Cur().quoted &&
                _stricmp(c.Cur().text.c_str(), "local") == 0) {
                c.Next();
                c.MarkOption();
                cmd.forceRotLocal = true;
            }
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    if (_stricmp(o.c_str(), "noautoik") == 0) { a.noAutoIK = true; return 1; }
    if (_stricmp(o.c_str(), "autoik") == 0) { a.noAutoIK = false; return 1; }
    // nocull: keep this animation whatever $animationcullmethod says, both as
    // unreferenced and as a duplicate of another one
    if (_stricmp(o.c_str(), "nocull") == 0) { a.nocull = true; return 1; }
    // demand loading, all no-ops without $animblocksize
    if (_stricmp(o.c_str(), "noanimblock") == 0) { a.disableAnimblocks = true; return 1; }
    if (_stricmp(o.c_str(), "noanimblockstall") == 0) {
        a.isFirstSectionLocal = true;
        return 1;
    }
    if (_stricmp(o.c_str(), "nostallframes") == 0) {
        if (!c.WantFloat("a frame count", t, a.numNostallFrames))
            return -1;
        return 1;
    }

    // loop fixups, all three of which imply the animation loops
    if (_stricmp(o.c_str(), "fudgeloop") == 0) {
        a.fudgeloop = true;
        a.flags |= kStudioLooping;
        return 1;
    }
    if (_stricmp(o.c_str(), "startloop") == 0) {
        if (a.looprestartpercent != 0.0f) {
            c.Fail(t.line, "startloop: percentstartloop is already set");
            return -1;
        }
        if (!c.WantInt("a start frame", t, a.looprestart))
            return -1;
        a.flags |= kStudioLooping;
        return 1;
    }
    if (_stricmp(o.c_str(), "percentstartloop") == 0) {
        if (a.looprestart != 0) {
            c.Fail(t.line, "percentstartloop: startloop is already set");
            return -1;
        }
        if (!c.WantFloat("a percentage", t, a.looprestartpercent))
            return -1;
        a.flags |= kStudioLooping;
        return 1;
    }

    // clip trim. `framestart` sets only the start, leaving the end at the source clip's
    // (ParseAnimationToken's bUseDefaultEndFrame); both ends are clamped to the clip in the compile
    // stage. blockname <name>: sample a specific clip out of a multi-clip source. stock studiomdl
    // also resets the frame range to that clip's, which the compile stage does by clamping to
    // whichever clip is picked.
    if (_stricmp(o.c_str(), "blockname") == 0) {
        if (!c.Want("a source clip name", t, a.blockname))
            return -1;
        return 1;
    }
    if (_stricmp(o.c_str(), "framestart") == 0) {
        if (!c.WantInt("a start frame", t, a.startframe))
            return -1;
        return 1;
    }
    // stock matches any "frame*" token; "frames" is the spelling seen in the wild.
    if (_stricmp(o.c_str(), "frame") == 0 || _stricmp(o.c_str(), "frames") == 0) {
        if (!c.WantInt("a start frame", t, a.startframe) ||
            !c.WantInt("an end frame", t, a.endframe))
            return -1;
        if (a.endframe < a.startframe) {
            c.Fail(t.line, "end frame before start frame");
            return -1;
        }
        return 1;
    }
    // numframes <n> (CMD_NUMFRAMES): force the clip to n frames, padding with
    // copies of the last frame or dropping the tail. Runs in command order.
    if (_stricmp(o.c_str(), "numframes") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::NumFrames;
        if (!c.WantInt("a frame count", t, cmd.numframes))
            return -1;
        if (cmd.numframes < 1 || cmd.numframes > lim::kMaxAnimFrames) {
            c.Fail(t.line, "numframes must be 1.." + std::to_string(lim::kMaxAnimFrames));
            return -1;
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }

    // per-animation transform. These replace the model-wide origin/rotation/
    // scale for this animation only.
    if (IsOriginWord(o)) {
        if (!c.WantFloat("an X offset", t, a.adjust.x) ||
            !c.WantFloat("a Y offset", t, a.adjust.y) ||
            !c.WantFloat("a Z offset", t, a.adjust.z))
            return -1;
        a.adjustSet = true;
        return 1;
    }
    if (_stricmp(o.c_str(), "rotate") == 0) {
        // z only, and the +90 composes exactly like $transformmodel angles
        float deg = 0.0f;
        if (!c.WantFloat("a rotation in degrees", t, deg))
            return -1;
        a.rotation = pm::RadianEuler{0.0f, 0.0f, (deg + 90.0f) * pm::kDeg2Rad};
        a.rotationSet = true;
        return 1;
    }
    if (IsAnglesWord(o)) {
        float p = 0.0f, y = 0.0f, r = 0.0f;
        if (!c.WantFloat("a pitch", t, p) || !c.WantFloat("a yaw", t, y) ||
            !c.WantFloat("a roll", t, r))
            return -1;
        a.rotation = pm::RadianEuler{p * pm::kDeg2Rad, y * pm::kDeg2Rad,
                                     (r + 90.0f) * pm::kDeg2Rad};
        a.rotationSet = true;
        return 1;
    }
    if (_stricmp(o.c_str(), "scale") == 0) {
        if (!c.WantFloat("a scale", t, a.scale))
            return -1;
        return 1;
    }
    if (_stricmp(o.c_str(), "weightlist") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Weights;
        if (!c.Want("a weightlist name", t, cmd.name))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    if (_stricmp(o.c_str(), "subtract") == 0 || _stricmp(o.c_str(), "presubtract") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Subtract;
        cmd.presubtract = (_stricmp(o.c_str(), "presubtract") == 0);
        if (!c.Want("an animation name", t, cmd.name) ||
            !c.WantInt("a frame", t, cmd.frame))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // fixuploop <start> <end>  (CMD_FIXUP): spread the difference between the
    // overlapping first/last frames over <start> frames back from the end and
    // <end> frames in from the start. `start` is negative.
    if (_stricmp(o.c_str(), "fixuploop") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::FixupLoop;
        if (!c.WantInt("a start frame", t, cmd.fixupStart) ||
            !c.WantInt("an end frame", t, cmd.fixupEnd))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // walkframe <frame> <controls...>
    // walkalignto <frame> <anim> <controls...>
    // walkalign <frame> <anim> <controls...> <refframe> <srcframe>
    // Extract the root bone's travel up to <frame> into a movement key.
    if (_stricmp(o.c_str(), "walkframe") == 0 ||
        _stricmp(o.c_str(), "walkalignto") == 0 ||
        _stricmp(o.c_str(), "walkalign") == 0) {
        const bool ref = (_stricmp(o.c_str(), "walkframe") != 0);
        const bool explicitFrames = (_stricmp(o.c_str(), "walkalign") == 0);
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = ref ? cm::CompileInput::InAnim::InCmd::RefMotion
                       : cm::CompileInput::InAnim::InCmd::Motion;
        if (!c.WantInt("an end frame", t, cmd.motionEndFrame))
            return -1;
        cmd.srcframe = cmd.motionEndFrame;
        if (ref) {
            if (!c.Want("an animation name", t, cmd.name))
                return -1;
        }
        for (;;) {
            if (c.AtCommand() || c.Eof() || c.Cur().quoted || c.Cur().line != t.line)
                break;
            const int ctrl = LookupControl(c.Cur().text);
            if (ctrl == -1)
                break;
            cmd.motiontype |= ctrl;
            c.pos++;
            c.MarkOption();
        }
        if (cmd.motiontype == 0) {
            c.Fail(t.line, "\"" + o + "\": missing motion controls");
            return -1;
        }
        if (explicitFrames &&
            (!c.WantInt("a reference frame", t, cmd.destframe) ||
             !c.WantInt("a source frame", t, cmd.srcframe)))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // motionrollback <seconds>: how far before the last frame whole-animation
    // motion extraction stops, so a non-looping clip does not pop
    // Inert unless the clip also has a motion control.
    if (_stricmp(o.c_str(), "motionrollback") == 0) {
        if (!c.WantFloat("a rollback in seconds", t, a.motionrollback))
            return -1;
        return 1;
    }
    // a bare motion control on an $animation sets the clip's motiontype
    // (ParseAnimationToken's lookupControl fallthrough)
    {
        const int ctrl = LookupControl(o);
        if (ctrl != -1) {
            a.motiontype |= ctrl;
            return 1;
        }
    }
    // match <anim>  (CMD_MATCH): rotate every frame so this clip's first frame
    // lines up with the reference animation's first frame.
    if (_stricmp(o.c_str(), "match") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Match;
        if (!c.Want("an animation name", t, cmd.name))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // matchblend <anim> <srcframe> <destframe> <pre> <post> (CMD_MATCHBLEND):
    // like `match`, but the correction is only applied around <destframe>,
    // ramped in over <pre> frames before and <post> frames after.
    if (_stricmp(o.c_str(), "matchblend") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::MatchBlend;
        if (!c.Want("an animation name", t, cmd.name) ||
            !c.WantInt("a source frame", t, cmd.srcframe) ||
            !c.WantInt("a destination frame", t, cmd.destframe) ||
            !c.WantInt("a pre-blend frame count", t, cmd.matchPre) ||
            !c.WantInt("a post-blend frame count", t, cmd.matchPost))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // transformbone <bone> [origin x y z] [angles p y r]: offset one bone across
    // every frame of the clip, relative to its parent (world for a root bone).
    // Not a stock studiomdl option. Both clauses are optional and independent,
    // so `transformbone <bone>` alone is a no-op. They must sit on the command's
    // own line - `origin` and `angles` are per-animation options in their own
    // right, and a greedy scan would swallow the next line's.
    if (_stricmp(o.c_str(), "transformbone") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::TransformBone;
        cm::AnimBoneTransform& bt = cmd.xform;
        if (!c.Want("a bone name", t, bt.bone))
            return -1;
        for (;;) {
            if (c.AtCommand() || c.Eof() || c.Cur().quoted || c.Cur().line != t.line)
                break;
            const std::string n = c.Cur().text;
            if (IsOriginWord(n)) {
                if (bt.originSet) {
                    c.Fail(c.Cur().line, "transformbone: origin written twice");
                    return -1;
                }
                c.pos++;
                c.MarkOption();
                if (!c.WantFloat("an X offset", t, bt.origin.x) ||
                    !c.WantFloat("a Y offset", t, bt.origin.y) ||
                    !c.WantFloat("a Z offset", t, bt.origin.z))
                    return -1;
                bt.originSet = true;
            } else if (IsAnglesWord(n)) {
                if (bt.anglesSet) {
                    c.Fail(c.Cur().line, "transformbone: angles written twice");
                    return -1;
                }
                c.pos++;
                c.MarkOption();
                float p = 0.0f, y = 0.0f, r = 0.0f;
                if (!c.WantFloat("a pitch", t, p) || !c.WantFloat("a yaw", t, y) ||
                    !c.WantFloat("a roll", t, r))
                    return -1;
                // plain pitch/yaw/roll, like $definebone - no rootxform +90
                bt.angles = pm::RadianEuler{p * pm::kDeg2Rad, y * pm::kDeg2Rad,
                                            r * pm::kDeg2Rad};
                bt.anglesSet = true;
            } else {
                break;
            }
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // matchposition <bone> [axes...]: after `subtract`, zero that bone's position delta
    // on the named axes (x, y, z or combined like xy/xyz; all three when none), e.g.
    // keep the pelvis height a proportions delta would otherwise lift. Not stock.
    // Not recommended unless you know the trade-off: children keep their own deltas,
    // so pinning the pelvis sinks the feet by the same amount.
    if (_stricmp(o.c_str(), "matchposition") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::MatchPosition;
        if (!c.Want("a bone name", t, cmd.alignBone))
            return -1;
        while (!c.AtCommand() && !c.Eof() && !c.Cur().quoted && c.Cur().line == t.line) {
            const std::string& n = c.Cur().text;
            int bits = 0;
            for (char ch : n) {
                const int bit = (ch == 'x' || ch == 'X')   ? 0x0001  // STUDIO_X
                                : (ch == 'y' || ch == 'Y') ? 0x0002  // STUDIO_Y
                                : (ch == 'z' || ch == 'Z') ? 0x0004  // STUDIO_Z
                                                           : 0;
                if (!bit) {
                    bits = 0;
                    break;
                }
                bits |= bit;
            }
            if (!bits)
                break;
            cmd.motiontype |= bits;
            c.pos++;
            c.MarkOption();
        }
        if (!cmd.motiontype)
            cmd.motiontype = 0x0001 | 0x0002 | 0x0004;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // copypose <anim|seq|bindpose> <srcframe> <start> <end> [fadein <f>]
    // [fadeout <f>] [position|rotation]: hold one frame of another clip across a
    // frame range of this one. Not a stock studiomdl option. The trailing
    // clauses are optional and may be written in any order; naming neither
    // channel copies both. The source pose is taken exactly as it stands - a
    // `scale` or `ignorescale` mismatch between the two clips is copied through,
    // not compensated for.
    // `bindpose` is a reserved source: the compile's own bind pose, read as data
    // rather than as a clip, so no other command can have edited it first.
    if (_stricmp(o.c_str(), "copypose") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::CopyPose;
        if (!c.Want("an animation or sequence name", t, cmd.name) ||
            !c.WantInt("a source frame", t, cmd.srcframe) ||
            !c.WantInt("a start frame", t, cmd.destframe) ||
            !c.WantInt("an end frame", t, cmd.copyEndFrame))
            return -1;
        if (_stricmp(cmd.name.c_str(), "bindpose") == 0) {
            cmd.copyBindPose = true;
            cmd.name.clear();
        }
        if (cmd.srcframe < 0) {
            c.Fail(t.line, "copypose: source frame must be >= 0");
            return -1;
        }
        // the bind pose is one pose, so any frame but 0 is a mistake rather
        // than a clamp
        if (cmd.copyBindPose && cmd.srcframe != 0) {
            c.Fail(t.line, "copypose: bindpose has only frame 0");
            return -1;
        }
        if (cmd.copyEndFrame < cmd.destframe) {
            c.Fail(t.line, "copypose: end frame before start frame");
            return -1;
        }
        // The optional clauses must sit on the command's own line: `fadein` and
        // `fadeout` are $sequence options too, so a greedy scan would silently
        // eat the next line's `fadeout 0.2` as a fade width in frames.
        bool pos = false, rot = false, fin = false, fout = false;
        for (;;) {
            if (c.AtCommand() || c.Eof() || c.Cur().quoted || c.Cur().line != t.line)
                break;
            const std::string n = c.Cur().text;
            if (_stricmp(n.c_str(), "fadein") == 0) {
                if (fin) {
                    c.Fail(c.Cur().line, "copypose: fadein written twice");
                    return -1;
                }
                c.pos++;
                c.MarkOption();
                if (!c.WantFloat("a fade-in length in frames", t, cmd.fadeIn))
                    return -1;
                fin = true;
            } else if (_stricmp(n.c_str(), "fadeout") == 0) {
                if (fout) {
                    c.Fail(c.Cur().line, "copypose: fadeout written twice");
                    return -1;
                }
                c.pos++;
                c.MarkOption();
                if (!c.WantFloat("a fade-out length in frames", t, cmd.fadeOut))
                    return -1;
                fout = true;
            } else if (_stricmp(n.c_str(), "position") == 0) {
                c.pos++;
                c.MarkOption();
                pos = true;
            } else if (_stricmp(n.c_str(), "rotation") == 0) {
                c.pos++;
                c.MarkOption();
                rot = true;
            } else {
                break;
            }
        }
        if (cmd.fadeIn < 0.0f || cmd.fadeOut < 0.0f) {
            c.Fail(t.line, "copypose: fade lengths must be >= 0");
            return -1;
        }
        cmd.copyPos = pos || !rot;
        cmd.copyRot = rot || !pos;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // worldspaceblend <anim>
    // worldspaceblendloop <anim> <frame>
    // Blend this clip toward the reference animation in WORLD space, per bone, weighted by the
    // weightlist. The loop form samples it by cycle from <frame> instead of holding one frame.
    if (_stricmp(o.c_str(), "worldspaceblend") == 0 ||
        _stricmp(o.c_str(), "worldspaceblendloop") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::WorldspaceBlend;
        cmd.worldLoops = (_stricmp(o.c_str(), "worldspaceblendloop") == 0);
        if (!c.Want("an animation name", t, cmd.name))
            return -1;
        if (cmd.worldLoops && !c.WantInt("a start frame", t, cmd.srcframe))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // align family (CMD_AO): move this clip so one bone lands where the
    // reference animation has it.
    //   alignto    <anim>                          - root bone, X|Y, frame 0/0
    //   align      <anim> <controls...> <sf> <df>
    //   alignboneto <bone> <anim>
    //   alignbone   <bone> <anim> <controls...> <sf> <df>
    if (_stricmp(o.c_str(), "alignto") == 0 || _stricmp(o.c_str(), "align") == 0 ||
        _stricmp(o.c_str(), "alignboneto") == 0 ||
        _stricmp(o.c_str(), "alignbone") == 0) {
        const bool named = (_stricmp(o.c_str(), "alignboneto") == 0 ||
                            _stricmp(o.c_str(), "alignbone") == 0);
        const bool wholeClip = (_stricmp(o.c_str(), "alignto") == 0 ||
                                _stricmp(o.c_str(), "alignboneto") == 0);
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Align;
        if (named && !c.Want("a bone name", t, cmd.alignBone))
            return -1;
        if (!c.Want("an animation name", t, cmd.name))
            return -1;
        if (wholeClip) {
            cmd.motiontype = 0x0001 | 0x0002; // STUDIO_X | STUDIO_Y
        } else {
            // motion controls run until a token that is not one; the next two
            // are then the source and destination frames
            for (;;) {
                if (c.AtCommand() || c.Eof() || c.Cur().quoted)
                    break;
                const int ctrl = LookupControl(c.Cur().text);
                if (ctrl == -1)
                    break;
                cmd.motiontype |= ctrl;
                c.pos++;
                c.MarkOption();
            }
            if (cmd.motiontype == 0) {
                c.Fail(t.line, "\"" + o + "\": missing motion controls "
                               "(expected X/Y/Z/XR/YR/ZR)");
                return -1;
            }
            if (!c.WantInt("a source frame", t, cmd.srcframe) ||
                !c.WantInt("a destination frame", t, cmd.destframe))
                return -1;
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // appendanim <anim>  (CMD_APPENDANIM): tack another clip's frames onto the
    // end of this one.
    if (_stricmp(o.c_str(), "appendanim") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::AppendAnim;
        if (!c.Want("an animation name", t, cmd.name))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // bonedriver <bone> [axis x|y|z] [value <f>] [range <s> <p> <t> <e>]
    // (CMD_BONEDRIVER): overwrite one position axis of a bone. Without `range`
    // every frame gets the value; with it the value is smoothstep-ramped in.
    // This is NOT the procedural-bone $driverbone - it just edits frames.
    if (_stricmp(o.c_str(), "bonedriver") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::BoneDriver;
        if (!c.Want("a bone name", t, cmd.alignBone))
            return -1;
        // each clause is optional, and stock checks them in this fixed order
        if (!c.AtCommand() && !c.Cur().quoted &&
            _stricmp(c.Cur().text.c_str(), "axis") == 0) {
            c.pos++;
            c.MarkOption();
            std::string axis;
            if (!c.WantOption("an axis (x/y/z)", t, axis))
                return -1;
            if (_stricmp(axis.c_str(), "x") == 0) cmd.driverAxis = 0;
            else if (_stricmp(axis.c_str(), "y") == 0) cmd.driverAxis = 1;
            else if (_stricmp(axis.c_str(), "z") == 0) cmd.driverAxis = 2;
            else {
                c.Fail(t.line, "unknown bonedriver axis \"" + axis + "\"");
                return -1;
            }
        }
        if (!c.AtCommand() && !c.Cur().quoted &&
            _stricmp(c.Cur().text.c_str(), "value") == 0) {
            c.pos++;
            c.MarkOption();
            if (!c.WantFloat("a value", t, cmd.driverValue))
                return -1;
        }
        if (!c.AtCommand() && !c.Cur().quoted &&
            _stricmp(c.Cur().text.c_str(), "range") == 0) {
            c.pos++;
            c.MarkOption();
            cmd.driverAll = false;
            if (!c.WantInt("a start frame", t, cmd.driverStart) ||
                !c.WantInt("a peak frame", t, cmd.driverPeak) ||
                !c.WantInt("a tail frame", t, cmd.driverTail) ||
                !c.WantInt("an end frame", t, cmd.driverEnd))
                return -1;
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // rotateto <degrees>  (CMD_ANGLE): rotate the whole clip about Z so it ends
    // up facing the given yaw.
    if (_stricmp(o.c_str(), "rotateto") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::Angle;
        if (!c.WantFloat("an angle in degrees", t, cmd.angle))
            return -1;
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    // discardchannels { anim origin|angles <axes> | bone <name> [origin <axes>] [angles <axes>] }
    // `anim` hits every bone; a `bone` with no clause drops that bone from the clip.
    // Axes are x/y/z or a combination, all three when omitted. Not a stock option.
    if (_stricmp(o.c_str(), "discardchannels") == 0) {
        cm::CompileInput::InAnim::InCmd cmd;
        cmd.kind = cm::CompileInput::InAnim::InCmd::DiscardChannels;
        if (c.AtCommand() || c.Cur().quoted || c.Cur().text != "{") {
            c.Fail(t.line, "discardchannels expects '{'");
            return -1;
        }
        c.pos++;

        for (;;) {
            if (c.AtCommand()) {
                c.Fail(t.line, "discardchannels is missing '}'");
                return -1;
            }
            const Token e = c.toks[c.pos++];
            if (!e.quoted && e.text == "}")
                break;
            c.MarkOption();

            cm::ChannelDiscard d;
            if (!e.quoted && _stricmp(e.text.c_str(), "anim") == 0) {
                if (c.AtCommand() || c.Cur().quoted ||
                    !(IsOriginWord(c.Cur().text) || IsAnglesWord(c.Cur().text))) {
                    c.Fail(e.line, "discardchannels anim expects origin or angles");
                    return -1;
                }
                const bool position = IsOriginWord(c.Cur().text);
                c.pos++;
                c.MarkOption();
                (position ? d.posAxes : d.rotAxes) = ReadAxisBits(c);
            } else if (!e.quoted && _stricmp(e.text.c_str(), "bone") == 0) {
                if (!c.Want("a bone name", t, d.bone))
                    return -1;
                while (!c.AtCommand() && !c.Cur().quoted &&
                       (IsOriginWord(c.Cur().text) || IsAnglesWord(c.Cur().text))) {
                    const bool position = IsOriginWord(c.Cur().text);
                    c.pos++;
                    c.MarkOption();
                    (position ? d.posAxes : d.rotAxes) |= ReadAxisBits(c);
                }
                d.wholeBone = !d.posAxes && !d.rotAxes;
            } else {
                c.Fail(e.line, "discardchannels: unknown entry \"" + e.text +
                               "\" (expected anim or bone)");
                return -1;
            }
            cmd.discards.push_back(std::move(d));
        }

        if (cmd.discards.empty()) {
            c.Fail(t.line, "discardchannels is empty");
            return -1;
        }
        a.cmds.push_back(std::move(cmd));
        return 1;
    }
    if (_stricmp(o.c_str(), "cmdlist") == 0) {
        std::string name;
        if (!c.Want("a $cmdlist name", t, name))
            return -1;
        auto it = c.cmdlists.find(name);
        if (it == c.cmdlists.end()) {
            c.Fail(t.line, "unknown cmdlist \"" + name + "\"");
            return -1;
        }
        // splice the stored body in where the option stood - it is then parsed
        // exactly as if written inline, so a cmdlist supports whatever the
        // option parser does and grows with it. $cmdlist rejects nesting, so
        // this cannot expand forever.
        c.SpliceAt(c.pos, it->second);
        return 1;
    }
    if (const char* why = UnsupportedAnimOption(o)) {
        c.Fail(t.line, "\"" + o + "\": " + why);
        return -1;
    }
    return 0;
}

// $cmdlist <name> { <animation options> ... }. The body is kept as raw tokens, not parsed here -
// `cmdlist <name>` splices it into an $animation / $sequence option stream verbatim.
bool CmdCmdList(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    if (c.cmdlists.count(name))
        return c.Fail(cmd.line, "duplicate $cmdlist \"" + name + "\"");

    std::vector<Token> body;
    const bool savedRaw = c.rawCollect;
    c.rawCollect = true;
    bool braced = false;
    int depth = 0; // option blocks nested in the body, such as discardchannels { }
    if (!c.Eof() && !c.Cur().quoted && c.Cur().text == "{") {
        braced = true;
        c.pos++;
    }
    for (;;) {
        if (braced) {
            if (c.Eof()) {
                c.rawCollect = savedRaw;
                return c.Fail(cmd.line, "$cmdlist \"" + name + "\" is missing '}'");
            }
            if (!c.Cur().quoted && c.Cur().text == "}" && depth == 0) { c.pos++; break; }
        } else if (c.AtCommand()) {
            break;
        }
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "{")
            depth++;
        else if (!t.quoted && t.text == "}")
            depth--;
        if (!t.quoted && _stricmp(t.text.c_str(), "cmdlist") == 0) {
            c.rawCollect = savedRaw;
            return c.Fail(t.line, "$cmdlist \"" + name + "\" cannot nest a cmdlist");
        }
        body.push_back(t);
    }
    c.rawCollect = savedRaw;
    c.cmdlists[name] = std::move(body);
    return true;
}

// The option body of an $animation: a { } block, or options inline until the
// next $command. Shared with $append / $prepend / $continue, which re-open a
// finished clip and run more options into it (studiomdl ParseAnimation).
bool ParseAnimBody(QcReader& c, const Token& cmd, const std::string& name,
                   cm::CompileInput::InAnim& a) {
    bool braced = false;
    if (!c.Eof() && !c.Cur().quoted && c.Cur().text == "{") {
        braced = true;
        c.pos++;
    }
    int trailingLine = 0; // the line of the closing '}', where more options may follow it
    for (;;) {
        if (trailingLine && (c.Eof() || c.Cur().line != trailingLine))
            break;
        if (braced) {
            if (c.Eof())
                return c.Fail(cmd.line, cmd.text + " \"" + name + "\" is missing '}'");
            if (!c.Cur().quoted && c.Cur().text == "}") {
                trailingLine = c.Cur().line;
                c.pos++;
                braced = false;
                continue;
            }
        } else if (c.AtCommand()) {
            break;
        }
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const int r = ApplyAnimOption(c, t, a);
        if (r < 0)
            return false;
        if (r == 0)
            return c.Fail(t.line, cmd.text + " \"" + name +
                                  "\": unknown option \"" + t.text + "\"");
    }
    return true;
}

// $animation <name> <file> [options] $bindposeanimation <name> [options]: the same command without
// the file - the clip is the compile's own bind pose (loaded skeletons + $definebone), one frame
// unless `numframes` asks for more.
static bool CmdAnimationCommon(QcReader& c, const Token& cmd, bool bindpose) {
    std::string name, file;
    if (!c.Want("a name", cmd, name))
        return false;
    if (!bindpose && !c.Want("a source filename", cmd, file))
        return false;
    if (c.namedAnims.count(name))
        return c.Fail(cmd.line, "duplicate animation name \"" + name + "\"");

    cm::CompileInput::InAnim a;
    a.name = name;
    a.fps = c.defaultFps;
    a.motionrollback = c.defaultMotionRollback;
    if (bindpose) {
        a.bindpose = true;
        a.endframe = 0; // one frame unless `numframes` says otherwise
    } else {
        a.source = LoadSource(c, WithSourceExtension(c, file), cmd.line, /*morphSource=*/false,
                              /*edit=*/nullptr, source::LoadKind::Animation);
        if (!a.source)
            return false;
    }

    if (!ParseAnimBody(c, cmd, name, a))
        return false;

    return ApplyAnimation(c, cmd.line, std::move(a));
}

bool CmdAnimation(QcReader& c, const Token& cmd) { return CmdAnimationCommon(c, cmd, false); }
bool CmdBindPoseAnimation(QcReader& c, const Token& cmd) { return CmdAnimationCommon(c, cmd, true); }

// $declareanimation <name>: an empty STUDIO_OVERRIDE slot, filled in later by an $includemodel's
// animation. Must appear before anything that references it, matching stock file order.
bool CmdDeclareAnimation(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    if (c.namedAnims.count(name))
        return c.Fail(cmd.line, "duplicate animation name \"" + name + "\"");
    cm::CompileInput::InAnim a;
    a.name = name;
    a.isDeclare = true;
    a.flags |= kStudioOverride;
    c.namedAnims[name] = static_cast<int>(c.in.anims.size());
    c.in.anims.push_back(std::move(a));
    return true;
}

bool CmdDeclareSequence(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    ApplyDeclareSequence(c, std::move(name));
    return true;
}

bool CmdIncludeModel(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a compiled .mdl path", cmd, name))
        return false;
    return ApplyIncludeModel(c, cmd.line, cmd.text, name);
}

// ikrule <chain> <type> [type-args] [options]. Fills InIkRule, whose chain/type are resolved later
// in the compile stage.
static bool ParseIkRule(QcReader& c, const Token& cmd, std::vector<cm::CompileInput::InIkRule>& out) {
    cm::CompileInput::InIkRule rule;
    // stock leaves the ramp frames at calloc's 0 (only `range` or autosteps move them) and sets
    // contact to -1. Override the struct's -1 frame defaults so an unspecified range matches stock
    // studiomdl.
    rule.startframe = rule.peakframe = rule.tailframe = rule.endframe = 0;
    rule.contact = -1;
    if (!c.Want("an ik chain name", cmd, rule.chain))
        return false;

    std::string type;
    if (!c.WantOption("an ik rule type", cmd, type))
        return false;
    if (_stricmp(type.c_str(), "touch") == 0) {
        rule.type = "touch";
        if (!c.Want("a touch bone name", cmd, rule.touchBone))
            return false;
    } else if (_stricmp(type.c_str(), "footstep") == 0) {
        rule.type = "footstep";
    } else if (_stricmp(type.c_str(), "attachment") == 0) {
        rule.type = "attachment";
        if (!c.Want("an attachment name", cmd, rule.attachment))
            return false;
    } else if (_stricmp(type.c_str(), "release") == 0) {
        rule.type = "release";
    } else if (_stricmp(type.c_str(), "unlatch") == 0) {
        rule.type = "unlatch";
    } else if (_stricmp(type.c_str(), "autosteps") == 0) {
        rule.type = "footstep";
        rule.autosteps = true;
        if (!c.WantInt("a step count", cmd, rule.autostepsCount) ||
            !c.Want("a foot bone name", cmd, rule.autostepsBone))
            return false;
    } else {
        return c.Fail(cmd.line, "ikrule type \"" + type + "\": not yet supported "
                                "(expected touch/footstep/attachment/release/unlatch/autosteps)");
    }

    // trailing options, in any order
    for (;;) {
        if (c.AtCommand())
            break;
        if (!c.Cur().quoted && c.Cur().text == "}")
            break;
        if (c.Cur().quoted)
            break;
        const std::string o = c.Cur().text;
        const size_t option = c.pos;
        if (_stricmp(o.c_str(), "height") == 0) {
            c.pos++;
            if (!c.WantFloat("a height", cmd, rule.height)) return false;
            rule.heightSet = true;
        } else if (_stricmp(o.c_str(), "target") == 0) {
            c.pos++;
            if (!c.WantInt("a target slot", cmd, rule.slot)) return false;
            rule.slotSet = true;
        } else if (_stricmp(o.c_str(), "floor") == 0) {
            c.pos++;
            if (!c.WantFloat("a floor", cmd, rule.floor)) return false;
            rule.floorSet = true;
        } else if (_stricmp(o.c_str(), "pad") == 0) {
            c.pos++;
            float pad = 0.0f;
            if (!c.WantFloat("a pad", cmd, pad)) return false;
            rule.radius = pad / 2.0f;
            rule.radiusSet = true;
        } else if (_stricmp(o.c_str(), "radius") == 0) {
            c.pos++;
            if (!c.WantFloat("a radius", cmd, rule.radius)) return false;
            rule.radiusSet = true;
        } else if (_stricmp(o.c_str(), "contact") == 0) {
            c.pos++;
            if (!c.WantInt("a contact frame", cmd, rule.contact)) return false;
        } else if (_stricmp(o.c_str(), "range") == 0) {
            c.pos++;
            if (!c.WantFrame("a start frame", cmd, rule.startframe) ||
                !c.WantFrame("a peak frame", cmd, rule.peakframe) ||
                !c.WantFrame("a tail frame", cmd, rule.tailframe) ||
                !c.WantFrame("an end frame", cmd, rule.endframe))
                return false;
        } else if (_stricmp(o.c_str(), "usesequence") == 0) {
            c.pos++;
            rule.usesequence = true;
            rule.usesource = false;
        } else if (_stricmp(o.c_str(), "usesource") == 0) {
            c.pos++;
            rule.usesource = true;
            rule.usesequence = false;
        } else if (_stricmp(o.c_str(), "fakeorigin") == 0) {
            c.pos++;
            if (!c.WantFloat("an X offset", cmd, rule.fakeorigin.x) ||
                !c.WantFloat("a Y offset", cmd, rule.fakeorigin.y) ||
                !c.WantFloat("a Z offset", cmd, rule.fakeorigin.z))
                return false;
            rule.fakeoriginSet = true;
        } else if (_stricmp(o.c_str(), "fakerotate") == 0) {
            c.pos++;
            if (!c.WantFloat("a pitch", cmd, rule.fakerotate.x) ||
                !c.WantFloat("a yaw", cmd, rule.fakerotate.y) ||
                !c.WantFloat("a roll", cmd, rule.fakerotate.z))
                return false;
            rule.fakerotateSet = true;
        } else {
            break; // an unrecognized token belongs to the enclosing sequence
        }
        c.MarkOption(option);
    }

    out.push_back(std::move(rule));
    return true;
}

// event <name> <frame> [options]. `<name>` is either a numeric id or an event name; `[options]` is
// the free-form string the game reads (a sound name, a particle name, ...).
bool ParseEvent(QcReader& c, const Token& cmd, cm::CompileInput::InSequence& seq) {
    cm::SeqEvent ev;
    if (!c.Want("an event name or id", cmd, ev.name) ||
        !c.WantInt("an event frame", cmd, ev.frame))
        return false;
    if (ev.frame < 0)
        return c.Fail(cmd.line, "event \"" + ev.name + "\" frame must be >= 0");

    // stock reads the options token only when it is still on the event's line
    // (TokenAvailable), so an option-less event does not eat the next line
    if (!c.Eof() && c.Cur().line == cmd.line &&
        !(!c.Cur().quoted && c.Cur().text == "}"))
        ev.options = c.toks[c.pos++].text;
    // options is a char[64] on disk; a 64-char string fills it with no null
    if (ev.options.size() > 64)
        return c.Fail(cmd.line, "event \"" + ev.name + "\" options are longer "
                                "than 64 characters");

    seq.events.push_back(std::move(ev));
    if (seq.events.size() > static_cast<size_t>(pulse::limits::kMaxEvents))
        return c.Fail(cmd.line, "too many events in \"" + seq.name + "\"");
    return true;
}

// studiomdl lookupControl. The plain controls name a component to read
// (calcblend, align); the L-prefixed ones are motion-extraction channels, and
// LM/LQ pick how the extracted movement interpolates.
int LookupControl(const std::string& s) {
    static const struct { const char* name; int bit; } kControls[] = {
        {"X", 0x0001}, {"Y", 0x0002}, {"Z", 0x0004},
        {"XR", 0x0008}, {"YR", 0x0010}, {"ZR", 0x0020},
        {"LX", 0x0040}, {"LY", 0x0080}, {"LZ", 0x0100},
        {"LXR", 0x0200}, {"LYR", 0x0400}, {"LZR", 0x0800},
        {"LM", 0x1000}, {"LQ", 0x2000},
    };
    for (const auto& ctrl : kControls)
        if (_stricmp(s.c_str(), ctrl.name) == 0)
            return ctrl.bit;
    return -1;
}

// studiomdl LookupXNode: transition node ids are 1-based and an unknown name
// silently declares a new node.
int LookupXNode(QcReader& c, const std::string& name) {
    for (size_t i = 0; i < c.in.xnodes.size(); i++)
        if (_stricmp(c.in.xnodes[i].c_str(), name.c_str()) == 0)
            return static_cast<int>(i) + 1;
    c.in.xnodes.push_back(name);
    return static_cast<int>(c.in.xnodes.size());
}

// $skiptransition <node> <node> [<node> ...]: every ordered pair of the named nodes gets a direct
// route, so the graph does not route them through an intermediate node.
bool CmdSkipTransition(QcReader& c, const Token& cmd) {
    std::vector<int> list;
    while (!c.AtCommand())
        list.push_back(LookupXNode(c, c.toks[c.pos++].text));
    if (list.empty())
        return c.Fail(cmd.line, "$skiptransition expects at least one node name");
    for (size_t i = 0; i < list.size(); i++)
        for (size_t j = 0; j < list.size(); j++)
            if (list[i] != list[j])
                c.in.xnodeskips.emplace_back(list[i], list[j]);
    return true;
}

// $calctransitions: fill in multi-stage routes between nodes that have no direct transition.
bool CmdCalcTransitions(QcReader& c, const Token&) {
    c.in.multistageGraph = true;
    return true;
}

// $animationcullmethod <name> - which $animations survive to the .mdl. Replaces
// studiomdl's -cullanims launch option, whose cull is "aggressive". Never
// removes anything but an animation. See CullAnimations() in sequences.cpp.
bool CmdAnimationCullMethod(QcReader& c, const Token& cmd) {
    std::string m;
    if (!c.WantOption("a cull method name", cmd, m))
        return false;
    if (_stricmp(m.c_str(), "aggressive") == 0)
        c.in.animCullMethod = cm::AnimCullMethod::Aggressive;
    else if (_stricmp(m.c_str(), "duplicates") == 0)
        c.in.animCullMethod = cm::AnimCullMethod::Duplicates;
    else if (_stricmp(m.c_str(), "none") == 0)
        c.in.animCullMethod = cm::AnimCullMethod::None;
    else
        return c.Fail(cmd.line, "unknown $animationcullmethod \"" + m +
                                "\" (expected aggressive/duplicates/none)");
    return true;
}

// ---------------------------------------------------------------------------
// Script-wide animation/sequence defaults. Each one takes effect for every
// $animation / $sequence declared after it, matching studiomdl's globals.
// ---------------------------------------------------------------------------

// $defaultfps <fps>: the fps a new animation starts with.
bool CmdDefaultFps(QcReader& c, const Token& cmd) {
    float fps = 0.0f;
    if (!c.WantFloat("a frame rate", cmd, fps))
        return false;
    if (fps <= 0.0f)
        return c.Fail(cmd.line, "$defaultfps must be > 0");
    c.defaultFps = fps;
    return true;
}

// $motionrollback <sec>: the motionrollback a new animation starts with. Per-anim `motionrollback`
// still overrides it.
bool CmdMotionRollback(QcReader& c, const Token& cmd) {
    float sec = 0.0f;
    if (!c.WantFloat("a rollback in seconds", cmd, sec))
        return false;
    if (sec < 0.0f)
        return c.Fail(cmd.line, "$motionrollback must be >= 0");
    c.defaultMotionRollback = sec;
    return true;
} // Not sure what does this do.

// $nosequence: accepted for stock-QC compatibility. A sequence-less model already compiles by
// default, so this is a no-op.
bool CmdNoSequence(QcReader&, const Token&) { return true; }

// $defaultfadein / $defaultfadeout <seconds>.
bool CmdDefaultFadeIn(QcReader& c, const Token& cmd) {
    return c.WantFloat("a time", cmd, c.defaultFadeIn);
}
bool CmdDefaultFadeOut(QcReader& c, const Token& cmd) {
    return c.WantFloat("a time", cmd, c.defaultFadeOut);
}

bool CmdLCaseAllSequences(QcReader& c, const Token&) {
    c.lcaseSequences = true;
    return true;
}

// $allowactivityname <name>: opt-in whitelist. Declare one and every $sequence activity must be on
// the list, so a typo'd ACT_ name fails the compile instead of silently becoming a new activity.
bool CmdAllowActivityName(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("an activity name", cmd, name))
        return false;
    c.allowedActivities.push_back(std::move(name));
    return true;
}

// $sectionframes <frames> <minframelimit>: animation compression sectioning. Stock's defaults are
// 30 120.
bool CmdSectionFrames(QcReader& c, const Token& cmd) {
    int frames = 0, minLimit = 0;
    if (!c.WantInt("a section length in frames", cmd, frames) ||
        !c.WantInt("a minimum frame limit", cmd, minLimit))
        return false;
    // a zero section length divides by zero downstream
    if (frames <= 0 || minLimit < 0)
        return c.Fail(cmd.line, "$sectionframes expects a length > 0 and a "
                                "minimum frame limit >= 0");
    c.in.sectionFrames = frames;
    c.in.minSectionFrameLimit = minLimit;
    return true;
}

// $animblocksize <size> [nostall] [highres|lowres] [numframes <1..4>] [cachehighres] [posdelta <f>]
// Turns on demand-loaded animation: the payload moves to models/<name>.ani in chunks of roughly
// <size> bytes. A value under 1024 is read as kilobytes, the way stock does, so "$animblocksize 8"
// means 8 KB.
//
// lowres is the encoding every game reads and the default. highres is the frame encoding, which
// only L4D2, SFM and GMod read; stock studiomdl defaults to it in the L4D2 and SFM branches.
bool CmdAnimBlockSize(QcReader& c, const Token& cmd) {
    int size = 0;
    if (!c.WantInt("a block size in bytes", cmd, size))
        return false;
    if (size < 0)
        return c.Fail(cmd.line, "$animblocksize expects a size >= 0");
    if (size < 1024)
        size *= 1024;
    c.in.animblocksize = size;

    bool formGiven = false;
    while (!c.AtCommand()) {
        const std::string o = c.Next()->text;
        c.MarkOption();
        if (_stricmp(o.c_str(), "nostall") == 0) {
            c.in.noAnimblockStall = true;
        } else if (_stricmp(o.c_str(), "highres") == 0) {
            c.in.animblockHighRes = true;
            formGiven = true;
        } else if (_stricmp(o.c_str(), "lowres") == 0) {
            c.in.animblockHighRes = false;
            formGiven = true;
        } else if (_stricmp(o.c_str(), "numframes") == 0) {
            int n = 0;
            if (!c.WantInt("a zero-frame count", cmd, n))
                return false;
            c.in.maxZeroFrames = n < 1 ? 1 : (n > 4 ? 4 : n);
        } else if (_stricmp(o.c_str(), "cachehighres") == 0) {
            c.in.zeroFramesHighres = true;
        } else if (_stricmp(o.c_str(), "posdelta") == 0) {
            if (!c.WantFloat("a position delta", cmd, c.in.minZeroFramePosDelta))
                return false;
        } else {
            return c.Fail(cmd.line, "unknown option \"" + o + "\" on $animblocksize");
        }
    }

    if (size > 0 && !formGiven)
        pulse::diag::WarnAt({c.Path(), cmd.line},
                            "$animblocksize without lowres or highres - using lowres, which every "
                            "game reads. highres is only for L4D2, SFM and GMod");
    return true;
}

// $bonesaveframe <bone> [position] [rotation] [rotation64] Names a bone whose pose is cached in the
// .mdl so the model can be posed before its .ani block finishes loading. Stating any entry replaces
// the writer's automatic choice for EVERY bone, so a script that uses this must list all the bones
// it wants cached.
bool CmdBoneSaveFrame(QcReader& c, const Token& cmd) {
    cm::BoneSaveFrame bsf;
    if (!c.Want("a bone name", cmd, bsf.name))
        return false;
    while (!c.AtCommand()) {
        const std::string o = c.Next()->text;
        c.MarkOption();
        if (_stricmp(o.c_str(), "position") == 0)
            bsf.savePos = true;
        else if (_stricmp(o.c_str(), "rotation") == 0)
            bsf.saveRot = true;
        else if (_stricmp(o.c_str(), "rotation64") == 0)
            bsf.saveRot64 = true;
        else
            return c.Fail(cmd.line, "unknown option \"" + o + "\" on $bonesaveframe : " + bsf.name);
    }
    c.in.boneSaveFrames.push_back(std::move(bsf));
    return true;
}

} // namespace pulse::loader::detail
