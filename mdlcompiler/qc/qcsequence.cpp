// qcsequence.cpp - $sequence, $append, pose parameters, IK chains and weight lists.

#include "qc/qccommands.h"

#include <algorithm>
#include <cctype>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "script/studioflags.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// studiomdl sequence options we deliberately do not accept. Returns the reason,
// or null if `o` is not one of them.
static const char* UnsupportedSeqOption(const std::string& o) {
    // `deform` never shipped: the only call site is inside a comment block and does not exist.
    if (_stricmp(o.c_str(), "deform") == 0)
        return "never implemented in studiomdl either";
    return nullptr;
}

// $sequence <name> <animref...> [options] or $sequence <name> { ... }. $bindposesequence takes the
// same options minus animation refs - its one animation is the bind pose, so a non-option token is
// an error, not a file to load. `blends` collects discovered animation indices for the caller's
// post-processing. `isAppend` ($append/$prepend/$continue reopening a finished sequence) still
// applies options but adds no further blend animation.
static bool ParseSeqBody(QcReader& c, const Token& cmd, cm::CompileInput::InSequence& seq,
                  std::vector<int>& blends, bool bindpose, bool isAppend) {
    bool braced = false;
    if (!c.Eof() && !c.Cur().quoted && c.Cur().text == "{") {
        braced = true;
        c.pos++;
    }

    // nested braces inside the body, stock's ParseSequence `depth`. This is what
    // makes the conventional `{ event 5004 5 "sound" }` wrapper legal.
    int depth = 0;
    int trailingLine = 0; // the line of the closing '}', where more options may follow it

    for (;;) {
        if (trailingLine && depth == 0 && (c.Eof() || c.Cur().line != trailingLine))
            break;
        if (braced) {
            if (c.Eof())
                return c.Fail(cmd.line, cmd.text + " \"" + seq.name + "\" is missing '}'");
            if (!c.Cur().quoted && c.Cur().text == "}") {
                const int line = c.Cur().line;
                c.pos++;
                if (depth > 0) { depth--; continue; }
                braced = false;
                trailingLine = line;
                continue;
            }
        } else if (c.AtCommand()) {
            break;
        }

        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const std::string& o = t.text;

        if (!t.quoted && o == "{") { depth++; continue; }
        if (!t.quoted && o == "}") {
            // in a braced body the closing brace is handled above, so reaching
            // here means an unbraced sequence saw one
            if (depth == 0)
                return c.Fail(t.line, cmd.text + " \"" + seq.name + "\": unexpected '}'");
            depth--;
            if (trailingLine)
                trailingLine = t.line;
            continue;
        }

        // --- sequence-level options (checked before animation options, exactly
        //     like stock ParseSequence) ---
        if (!t.quoted) {
            if (_stricmp(o.c_str(), "activity") == 0 || HasActPrefix(o)) {
                if (_stricmp(o.c_str(), "activity") == 0) {
                    if (!c.Want("an activity name", t, seq.activityname))
                        return false;
                } else {
                    c.DropOption(t);
                    seq.activityname = o; // ACT_* shorthand: the token is the name
                }
                // $allowactivityname whitelist, checked where stock checks it
                if (!c.allowedActivities.empty()) {
                    bool ok = false;
                    for (const std::string& n : c.allowedActivities)
                        if (n == seq.activityname) { ok = true; break; }
                    if (!ok)
                        return c.Fail(t.line, "unknown sequence activity \"" +
                                              seq.activityname + "\" in \"" + seq.name +
                                              "\" (not in $allowactivityname)");
                }
                // optional integer weight; absent -> -1
                if (c.NextIsInt()) {
                    if (!c.WantInt("an activity weight", t, seq.actweight))
                        return false;
                    if (seq.actweight == 0)
                        return c.Fail(t.line, "activity \"" + seq.activityname +
                                              "\" weight must be a nonzero integer");
                } else {
                    seq.actweight = -1;
                }
                continue;
            }
            if (_stricmp(o.c_str(), "snap") == 0) { seq.flags |= kStudioSnap; continue; }
            if (_stricmp(o.c_str(), "autoplay") == 0) { seq.flags |= kStudioAutoplay; continue; }
            if (_stricmp(o.c_str(), "hidden") == 0) { seq.flags |= kStudioHidden; continue; }
            if (_stricmp(o.c_str(), "realtime") == 0) { seq.flags |= kStudioRealtime; continue; }
            if (_stricmp(o.c_str(), "post") == 0) { seq.flags |= kStudioPost; continue; }
            if (_stricmp(o.c_str(), "delta") == 0) {
                seq.flags |= kStudioDelta | kStudioPost;
                continue;
            }
            if (_stricmp(o.c_str(), "predelta") == 0) { seq.flags |= kStudioDelta; continue; }
            if (_stricmp(o.c_str(), "worldspace") == 0) {
                seq.flags |= kStudioWorld | kStudioPost;
                continue;
            }
            if (_stricmp(o.c_str(), "worldrelative") == 0) {
                seq.flags |= kStudioWorldAndRelative | kStudioPost;
                continue;
            }
            // rootdriver <bone>: the engine derives a root transform from this
            // bone's motion (STUDIO_ROOTXFORM)
            if (_stricmp(o.c_str(), "rootdriver") == 0) {
                seq.flags |= kStudioRootXform;
                if (!c.Want("a bone name", t, seq.rootdriverBone))
                    return false;
                continue;
            }
            if (_stricmp(o.c_str(), "exitphase") == 0) {
                if (!c.WantFloat("a phase", t, seq.exitphase)) return false;
                continue;
            }
            // posecycle <param>: the sequence's cycle is driven by a pose
            // parameter instead of time. The parameter is resolved (and
            // auto-created) in the compile stage, like `blend`.
            if (_stricmp(o.c_str(), "posecycle") == 0) {
                seq.flags |= kStudioCyclePose;
                if (!c.Want("a pose parameter name", t, seq.posecycle))
                    return false;
                continue;
            }
            if (_stricmp(o.c_str(), "fadein") == 0) {
                if (!c.WantFloat("a time", t, seq.fadeintime)) return false;
                continue;
            }
            if (_stricmp(o.c_str(), "fadeout") == 0) {
                if (!c.WantFloat("a time", t, seq.fadeouttime)) return false;
                continue;
            }
            if (_stricmp(o.c_str(), "blendwidth") == 0) {
                if (!c.WantInt("a blend width", t, seq.blendwidth)) return false;
                continue;
            }
            if (_stricmp(o.c_str(), "blend") == 0) {
                if (seq.numblendparams >= 2)
                    return c.Fail(t.line, cmd.text + " \"" + seq.name +
                                          "\": more than 2 blend parameters");
                auto& bp = seq.blendparams[seq.numblendparams++];
                if (!c.Want("a pose parameter name", t, bp.parameter) ||
                    !c.WantFloat("a start value", t, bp.min) ||
                    !c.WantFloat("an end value", t, bp.max))
                    return false;
                continue;
            }
            // calcblend <param> <attachment> <control>: derive this axis's pose
            // range from how the attachment moves across the grid.
            if (_stricmp(o.c_str(), "calcblend") == 0) {
                if (seq.numblendparams >= 2)
                    return c.Fail(t.line, cmd.text + " \"" + seq.name +
                                          "\": more than 2 blend parameters");
                const int slot = seq.numblendparams;
                auto& bp = seq.blendparams[seq.numblendparams++];
                std::string control;
                if (!c.Want("a pose parameter name", t, bp.parameter) ||
                    !c.Want("an attachment name", t, seq.paramattachment[slot]) ||
                    !c.Want("a motion control", t, control))
                    return false;
                const int ctrl = LookupControl(control);
                if (ctrl == -1)
                    return c.Fail(t.line, "unknown calcblend control \"" + control +
                                          "\" (expected X/Y/Z/XR/YR/ZR)");
                bp.calc = true; // range comes from the attachment, not min/max
                seq.paramcontrol[slot] = ctrl;
                continue;
            }
            if (_stricmp(o.c_str(), "blendref") == 0) {
                if (!c.Want("an animation name", t, seq.paramanim)) return false;
                continue;
            }
            if (_stricmp(o.c_str(), "blendcomp") == 0) {
                if (!c.Want("an animation name", t, seq.paramcompanim)) return false;
                continue;
            }
            if (_stricmp(o.c_str(), "blendcenter") == 0) {
                if (!c.Want("an animation name", t, seq.paramcenter)) return false;
                continue;
            }
            if (_stricmp(o.c_str(), "addlayer") == 0) {
                cm::CompileInput::InAutoLayer al;
                if (!c.Want("a sequence name", t, al.sequence))
                    return false;
                while (!c.AtCommand() && !c.Cur().quoted && c.Cur().text != "}" &&
                       _stricmp(c.Cur().text.c_str(), "local") == 0) {
                    al.flags |= kStudioAlLocal;
                    seq.flags |= kStudioLocal;
                    c.pos++;
                    c.MarkOption();
                }
                seq.autolayers.push_back(std::move(al));
                continue;
            }
            if (_stricmp(o.c_str(), "blendlayer") == 0) {
                cm::CompileInput::InAutoLayer al;
                if (!c.Want("a sequence name", t, al.sequence) ||
                    !c.WantFloat("a start frame", t, al.start) ||
                    !c.WantFloat("a peak frame", t, al.peak) ||
                    !c.WantFloat("a tail frame", t, al.tail) ||
                    !c.WantFloat("an end frame", t, al.end))
                    return false;
                for (;;) {
                    if (c.AtCommand() || c.Cur().quoted || c.Cur().text == "}")
                        break;
                    const std::string f = c.Cur().text;
                    if (_stricmp(f.c_str(), "xfade") == 0) { al.flags |= kStudioAlXfade; c.pos++; c.MarkOption(); }
                    else if (_stricmp(f.c_str(), "spline") == 0) { al.flags |= kStudioAlSpline; c.pos++; c.MarkOption(); }
                    else if (_stricmp(f.c_str(), "noblend") == 0) { al.flags |= kStudioAlNoblend; c.pos++; c.MarkOption(); }
                    else if (_stricmp(f.c_str(), "local") == 0) {
                        al.flags |= kStudioAlLocal;
                        seq.flags |= kStudioLocal;
                        c.pos++;
                        c.MarkOption();
                    } else if (_stricmp(f.c_str(), "poseparameter") == 0) {
                        c.pos++;
                        c.MarkOption();
                        al.flags |= kStudioAlPose;
                        if (!c.Want("a pose parameter name", t, al.poseparameter))
                            return false;
                    } else {
                        break;
                    }
                }
                seq.autolayers.push_back(std::move(al));
                continue;
            }
            if (_stricmp(o.c_str(), "iklock") == 0) {
                cm::IkLock lock;
                if (!c.Want("an ik chain name", t, lock.name) ||
                    !c.WantFloat("a position weight", t, lock.flPosWeight) ||
                    !c.WantFloat("a rotation weight", t, lock.flLocalQWeight))
                    return false;
                seq.iklocks.push_back(std::move(lock));
                continue;
            }
            if (_stricmp(o.c_str(), "event") == 0) {
                if (!ParseEvent(c, t, seq))
                    return false;
                continue;
            }
            // animtag <name> <cycle>: a named marker at a cycle fraction, resolved to a tag id at
            // runtime.
            if (_stricmp(o.c_str(), "animtag") == 0) {
                cm::SeqAnimTag tag;
                if (!c.Want("a tag name", t, tag.name) ||
                    !c.WantFloat("a cycle", t, tag.cycle))
                    return false;
                seq.animtags.push_back(std::move(tag));
                if (seq.animtags.size() > static_cast<size_t>(pulse::limits::kMaxTags))
                    return c.Fail(t.line, "too many animtags in \"" + seq.name + "\"");
                continue;
            }
            if (_stricmp(o.c_str(), "keyvalues") == 0) {
                if (!ParseKeyValues(c, t, seq.keyvalues))
                    return false;
                continue;
            }
            // transition graph. `node` is the both-ends form; `transition` goes
            // one way; `rtransition` is the same but reversible (nodeflags 1).
            if (_stricmp(o.c_str(), "node") == 0) {
                std::string n;
                if (!c.Want("a node name", t, n))
                    return false;
                seq.entrynode = seq.exitnode = LookupXNode(c, n);
                continue;
            }
            if (_stricmp(o.c_str(), "transition") == 0 ||
                _stricmp(o.c_str(), "rtransition") == 0) {
                std::string from, to;
                if (!c.Want("an entry node name", t, from) ||
                    !c.Want("an exit node name", t, to))
                    return false;
                seq.entrynode = LookupXNode(c, from);
                seq.exitnode = LookupXNode(c, to);
                if (_stricmp(o.c_str(), "rtransition") == 0)
                    seq.nodeflags |= 1;
                continue;
            }
            // activitymodifier <name> | activitymodifier { <name> ... }. Names are lowercased.
            if (_stricmp(o.c_str(), "activitymodifier") == 0 ||
                _stricmp(o.c_str(), "actmod") == 0) {
                std::string first;
                if (!c.Want("an activity modifier name", t, first))
                    return false;
                auto add = [&seq](std::string n) {
                    for (char& ch : n)
                        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                    seq.activitymodifiers.push_back(std::move(n));
                };
                if (first == "{") {
                    for (;;) {
                        const Token* m = c.Next();
                        if (!m)
                            return c.Fail(t.line, "activitymodifier block is missing '}'");
                        if (!m->quoted && m->text == "}")
                            break;
                        add(m->text);
                    }
                } else {
                    add(std::move(first));
                }
                if (seq.activitymodifiers.size() >
                    static_cast<size_t>(pulse::limits::kMaxActivityModifiers))
                    return c.Fail(t.line, "too many activity modifiers in \"" +
                                          seq.name + "\"");
                continue;
            }
            if (const char* why = UnsupportedSeqOption(o))
                return c.Fail(t.line, "\"" + o + "\": " + why);
        }

        // a sequence-body `ignorescale` fans out to the whole blend grid plus
        // blendref/blendcomp/blendcenter at compile; flag it here (it still
        // lands on blend anim 0 below like any option).
        if (!t.quoted && _stricmp(t.text.c_str(), "ignorescale") == 0)
            seq.ignorescale = true;

        // --- animation options apply to blend anim 0, once one exists (stock
        //     routes ParseAnimationToken to animations[0]) ---
        if (!blends.empty()) {
            const int r = ApplyAnimOption(c, t, c.in.anims[blends[0]]);
            if (r < 0)
                return false;
            if (r == 1)
                continue;
        }

        // a bind-pose sequence already has its animation, and an append re-opens
        // a sequence whose blend grid is already fixed - in neither case can a
        // token here be an animation reference, so it is just a bad option
        if (bindpose || isAppend)
            return c.Fail(t.line, cmd.text + " \"" + seq.name +
                                  "\": unknown option \"" + t.text + "\"");

        c.DropOption(t);

        // --- otherwise an animation reference: a named $animation, else a
        //     filename loaded as an implied "@<seq>" animation ---
        auto named = c.namedAnims.find(o);
        if (named != c.namedAnims.end()) {
            blends.push_back(named->second);
        } else {
            cm::CompileInput::InAnim a;
            // implied name is always "@<seq>" - stock studiomdl names every implied blend
            // identically; the string table dedups them
            a.name = "@" + seq.name;
            a.fps = c.defaultFps;
            a.motionrollback = c.defaultMotionRollback;
            a.source = LoadSource(c, WithSourceExtension(c, o), t.line, /*morphSource=*/false,
                                  /*edit=*/nullptr, source::LoadKind::Animation);
            if (!a.source)
                return false;
            blends.push_back(static_cast<int>(c.in.anims.size()));
            c.in.anims.push_back(std::move(a));
        }
    }
    return true;
}

static bool CmdSequenceCommon(QcReader& c, const Token& cmd, bool bindpose) {
    cm::CompileInput::InSequence seq;
    seq.fadeintime = c.defaultFadeIn;
    seq.fadeouttime = c.defaultFadeOut;
    if (!c.Want("a name", cmd, seq.name))
        return false;
    // $lcaseallsequences lowercases the $sequence name only
    if (c.lcaseSequences)
        for (char& ch : seq.name)
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));

    for (const auto& s : c.in.sequences)
        if (_stricmp(s.name.c_str(), seq.name.c_str()) == 0)
            return c.Fail(cmd.line, "duplicate sequence name \"" + seq.name + "\"");

    // blend animation indices as discovered (into c.in.anims). The first one
    // receives sequence-body animation options, matching stock ParseSequence's
    // ParseAnimationToken(animations[0]).
    std::vector<int> blends;
    // a bind-pose sequence gets its single implied animation up front, so the
    // animation options in the body land on it exactly as they would on an
    // implied file animation
    if (bindpose) {
        cm::CompileInput::InAnim a;
        a.name = "@" + seq.name;
        a.fps = c.defaultFps;
        a.motionrollback = c.defaultMotionRollback;
        a.bindpose = true;
        a.endframe = 0;
        blends.push_back(static_cast<int>(c.in.anims.size()));
        c.in.anims.push_back(std::move(a));
    }

    if (!ParseSeqBody(c, cmd, seq, blends, bindpose, /*isAppend=*/false))
        return false;

    if (blends.empty())
        return c.Fail(cmd.line, cmd.text + " \"" + seq.name + "\" has no animations");

    return ApplySequence(c, cmd.line, std::move(seq), std::move(blends), /*inherit=*/true);
}

bool CmdSequence(QcReader& c, const Token& cmd) { return CmdSequenceCommon(c, cmd, false); }
bool CmdBindPoseSequence(QcReader& c, const Token& cmd) { return CmdSequenceCommon(c, cmd, true); }

// $append / $prepend / $continue <name> [options]. Re-opens a $sequence or $animation - sequence
// looked up first, so a name shared between the two resolves to the sequence. $append puts new
// animation commands after the existing ones, $prepend before, $continue is $append with an
// optional body. A sequence append can edit blend animation 0 but not add blend animations (grid
// fixed at close).
enum class AppendMode { Append, Prepend, Continue };

static bool CmdAppendCommon(QcReader& c, const Token& cmd, AppendMode mode) {
    std::string name;
    if (!c.Want("a $sequence or $animation name", cmd, name))
        return false;

    // where the clip's command list ends now - everything the body adds past
    // this point is what $prepend moves to the front
    auto rotateForPrepend = [&](cm::CompileInput::InAnim& a, size_t before) {
        if (mode != AppendMode::Prepend)
            return true;
        if (a.cmds.size() == before)
            return c.Fail(cmd.line, cmd.text + " \"" + name +
                                    "\": no animation command to prepend");
        std::rotate(a.cmds.begin(), a.cmds.begin() + static_cast<ptrdiff_t>(before),
                    a.cmds.end());
        return true;
    };

    for (cm::CompileInput::InSequence& seq : c.in.sequences) {
        if (_stricmp(seq.name.c_str(), name.c_str()) != 0)
            continue;
        if (seq.isDeclare || seq.animIndex < 0)
            return c.Fail(cmd.line, cmd.text + " \"" + name +
                                    "\": a $declaresequence slot has no animation");
        std::vector<int> blends{seq.animIndex};
        const size_t before = c.in.anims[seq.animIndex].cmds.size();
        if (!ParseSeqBody(c, cmd, seq, blends, /*bindpose=*/false, /*isAppend=*/true))
            return false;
        return rotateForPrepend(c.in.anims[seq.animIndex], before);
    }

    // sequence names are compared case-insensitively above, so animations are
    // too rather than have the two disagree
    int animIndex = -1;
    for (const auto& kv : c.namedAnims) {
        if (_stricmp(kv.first.c_str(), name.c_str()) == 0) { animIndex = kv.second; break; }
    }
    if (animIndex < 0)
        return c.Fail(cmd.line, cmd.text + ": no $sequence or $animation named \"" +
                                name + "\"");

    cm::CompileInput::InAnim& a = c.in.anims[animIndex];
    const size_t before = a.cmds.size();
    if (!ParseAnimBody(c, cmd, name, a))
        return false;
    return rotateForPrepend(a, before);
}

bool CmdAppend(QcReader& c, const Token& cmd) { return CmdAppendCommon(c, cmd, AppendMode::Append); }
bool CmdPrepend(QcReader& c, const Token& cmd) { return CmdAppendCommon(c, cmd, AppendMode::Prepend); }
bool CmdContinue(QcReader& c, const Token& cmd) { return CmdAppendCommon(c, cmd, AppendMode::Continue); }

// ---------------------------------------------------------------------------
// $poseparameter / $ikchain / $ikautoplaylock - stock studiomdl syntax, 1:1.
// These feed the same CompileInput lists the $sequence blend/iklock/ikrule
// options reference by name, so they conventionally precede the sequences.
// ---------------------------------------------------------------------------

// $poseparameter <name> <min> <max> [wrap | loop <value>]. Re-declaring a name updates it in place,
// matching LookupPoseParameter.
bool CmdPoseParameter(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;

    cm::PoseParam* pp = nullptr;
    for (auto& e : c.in.poseparams)
        if (_stricmp(e.name.c_str(), name.c_str()) == 0) { pp = &e; break; }
    if (!pp) {
        c.in.poseparams.emplace_back();
        pp = &c.in.poseparams.back();
        pp->name = name;
    }

    // min / max are optional in stock (default 0); read them when present
    if (!c.AtCommand() && !c.WantFloat("a min value", cmd, pp->min))
        return false;
    if (!c.AtCommand() && !c.WantFloat("a max value", cmd, pp->max))
        return false;

    while (!c.AtCommand()) {
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && _stricmp(t.text.c_str(), "wrap") == 0) {
            pp->flags |= kStudioLooping;
            pp->loop = pp->max - pp->min;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "loop") == 0) {
            pp->flags |= kStudioLooping;
            if (!c.WantFloat("a loop value", t, pp->loop))
                return false;
        } else {
            return c.Fail(t.line, "$poseparameter \"" + name +
                                  "\": expected wrap or loop, got \"" + t.text + "\"");
        }
    }

    if (c.in.poseparams.size() > static_cast<size_t>(pulse::limits::kMaxPoseParam))
        return c.Fail(cmd.line, "too many pose parameters");
    return true;
}

// $ikchain <name> <endbone> [control value] [knee x y z] [height h] [pad p] [floor f] [center x y
// z].
bool CmdIkChain(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;

    for (const auto& e : c.in.ikchains)
        if (_stricmp(e.name.c_str(), name.c_str()) == 0) {
            while (!c.AtCommand())
                c.pos++;
            pulse::diag::Warnf("duplicate ikchain \"%s\" ignored\n", name.c_str());
            return true;
        }

    std::string endbone;
    if (!c.Want("an end bone name", cmd, endbone))
        return false;

    cm::IkChain chain;
    chain.name = name;
    chain.bonename = endbone;

    while (!c.AtCommand()) {
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const Token sub{cmd.text + " " + t.text, t.line, false};
        if (LookupControl(t.text) != -1) {
            float unused = 0.0f;
            if (!c.WantFloat("a control value", sub, unused))
                return false;
        } else if (_stricmp(t.text.c_str(), "knee") == 0) {
            if (!c.WantFloat("an X", sub, chain.link[0].kneeDir.x) ||
                !c.WantFloat("a Y", sub, chain.link[0].kneeDir.y) ||
                !c.WantFloat("a Z", sub, chain.link[0].kneeDir.z))
                return false;
        } else if (_stricmp(t.text.c_str(), "height") == 0) {
            if (!c.WantFloat("a height", sub, chain.height)) return false;
        } else if (_stricmp(t.text.c_str(), "pad") == 0) {
            float pad = 0.0f;
            if (!c.WantFloat("a pad", sub, pad)) return false;
            chain.radius = pad / 2.0f;
        } else if (_stricmp(t.text.c_str(), "floor") == 0) {
            if (!c.WantFloat("a floor", sub, chain.floor)) return false;
        } else if (_stricmp(t.text.c_str(), "center") == 0) {
            if (!c.WantFloat("an X", sub, chain.center.x) ||
                !c.WantFloat("a Y", sub, chain.center.y) ||
                !c.WantFloat("a Z", sub, chain.center.z))
                return false;
        }
    }

    return ApplyIkChain(c, cmd.line, std::move(chain));
}

// $ikautoplaylock <chain> <position_weight> <rotation_weight>.
bool CmdIkAutoplayLock(QcReader& c, const Token& cmd) {
    cm::IkLock lock;
    if (!c.Want("an ik chain name", cmd, lock.name) ||
        !c.WantFloat("a position weight", cmd, lock.flPosWeight) ||
        !c.WantFloat("a rotation weight", cmd, lock.flLocalQWeight))
        return false;
    return ApplyIkAutoplayLock(c, cmd.line, std::move(lock));
}

// Shared body for $weightlist / $defaultweightlist, inline or braced. Each `<bone> <weight>` adds
// an entry whose position weight defaults to the rotation weight; a following `posweight <val>`
// overrides the last entry's position weight. A nonzero posweight needs a nonzero weight.
static bool ParseWeightEntries(QcReader& c, const Token& cmd, const std::string& listname,
                        std::vector<cm::WeightList::Entry>& entries) {
    bool braced = false;
    if (!c.Eof() && !c.Cur().quoted && c.Cur().text == "{") {
        braced = true;
        c.pos++;
    }
    for (;;) {
        if (braced) {
            if (c.Eof())
                return c.Fail(cmd.line, "weightlist \"" + listname + "\" is missing '}'");
            if (!c.Cur().quoted && c.Cur().text == "}") { c.pos++; break; }
        } else if (c.AtCommand()) {
            break;
        }

        const Token t = c.toks[c.pos++];
        if (!t.quoted && _stricmp(t.text.c_str(), "posweight") == 0) {
            c.MarkOption();
            if (entries.empty())
                return c.Fail(t.line, "weightlist \"" + listname +
                                      "\": posweight before any bone");
            float pw = 0.0f;
            if (!c.WantFloat("a position weight", t, pw))
                return false;
            entries.back().posweight = pw;
            if (entries.back().weight == 0.0f && pw > 0.0f)
                return c.Fail(t.line, "weightlist \"" + listname + "\" bone \"" +
                                      entries.back().bone +
                                      "\": posweight > 0 needs weight > 0");
        } else {
            cm::WeightList::Entry entry;
            entry.bone = t.text;
            if (!c.WantFloat("a weight", t, entry.weight))
                return false;
            entry.posweight = entry.weight;
            entries.push_back(std::move(entry));
        }
    }
    return true;
}

// $weightlist <name> { <bone> <weight> [posweight <val>] ... }.
bool CmdWeightList(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    for (const auto& e : c.in.weightlists)
        if (_stricmp(e.name.c_str(), name.c_str()) == 0)
            return c.Fail(cmd.line, "duplicate weightlist \"" + name + "\"");
    cm::WeightList wl;
    wl.name = name;
    if (!ParseWeightEntries(c, cmd, name, wl.entries))
        return false;
    return ApplyWeightList(c, cmd.line, std::move(wl));
}

// $defaultweightlist { <bone> <weight> [posweight <val>] ... }. Fills weightlist slot 0;
// re-declaring replaces it.
bool CmdDefaultWeightList(QcReader& c, const Token& cmd) {
    c.in.defaultWeights.clear();
    return ParseWeightEntries(c, cmd, "<default>", c.in.defaultWeights);
}

} // namespace pulse::loader::detail
