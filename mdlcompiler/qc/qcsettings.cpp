// qcsettings.cpp - model-wide settings, transforms, bounds and key values.

#include "qc/qccommands.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "script/studioflags.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// Spellings shared by every X Y Z offset / pitch yaw roll option.
bool IsOriginWord(const std::string& w) {
    return _stricmp(w.c_str(), "origin") == 0 || _stricmp(w.c_str(), "position") == 0;
}
bool IsAnglesWord(const std::string& w) {
    return _stricmp(w.c_str(), "angles") == 0 || _stricmp(w.c_str(), "rotation") == 0;
}

// keyvalues { ... }, shared by the $keyvalues command and the $sequence option. The block between
// braces is re-emitted as text and copied into the .mdl unchanged; nesting is preserved and tokens
// inside a nested block come back out quoted, exactly like stock studiomdl.
bool ParseKeyValues(QcReader& c, const Token& cmd, std::string& out,
                    bool normalizeModelPaths) {
    const Token* brace = c.Next();
    if (!brace || brace->quoted || brace->text != "{")
        return c.Fail(cmd.line, cmd.text + " expects '{'");

    int level = 1;
    std::vector<bool> expectKey(2, true);
    std::vector<bool> modelKey(2, false);
    for (;;) {
        if (out.size() > static_cast<size_t>(lim::kMaxKeyValuesBytes))
            return c.Fail(cmd.line, cmd.text + ": keyvalue block exceeds " +
                                    std::to_string(lim::kMaxKeyValuesBytes) + " bytes");
        const Token* t = c.Next();
        if (!t)
            return c.Fail(cmd.line, cmd.text + ": keyvalue block missing matching braces");
        if (!t->quoted && t->text == "}") {
            if (--level <= 0)
                break;
            out += " }\n";
            expectKey.resize(static_cast<size_t>(level) + 1);
            modelKey.resize(static_cast<size_t>(level) + 1);
            expectKey[level] = true;
            modelKey[level] = false;
        } else if (!t->quoted && t->text == "{") {
            out += "{\n";
            expectKey[level] = true;
            modelKey[level] = false;
            level++;
            expectKey.resize(static_cast<size_t>(level) + 1, true);
            modelKey.resize(static_cast<size_t>(level) + 1, false);
        } else if (level > 1) {
            std::string value = t->text;
            if (expectKey[level]) {
                modelKey[level] = Lower(value) == "model";
                expectKey[level] = false;
            } else {
                // backslashes stop gib physics from restoring on save load
                if (normalizeModelPaths && modelKey[level] &&
                    value.find('\\') != std::string::npos) {
                    pulse::diag::WarnAt({c.Path(), t->line}, cmd.text + " model \"" + value +
                                        "\" uses backslashes - converted to forward slashes");
                    std::replace(value.begin(), value.end(), '\\', '/');
                }
                expectKey[level] = true;
                modelKey[level] = false;
            }
            out += "\"" + value + "\" ";
        } else {
            out += t->text + " ";
        }
    }
    return true;
}

// $keyvalues { ... }: the model-level block.
bool CmdKeyValues(QcReader& c, const Token& cmd) {
    return ParseKeyValues(c, cmd, c.in.keyvalues);
}

bool CmdCollisionText(QcReader& c, const Token& cmd) {
    return ParseKeyValues(c, cmd, c.in.physCollisionText, true);
}

// $modelarchetype <name> - replaces QC's $staticprop / $simpleprop flags.
bool CmdModelArchetype(QcReader& c, const Token& cmd) {
    std::string a;
    if (!c.WantOption("an archetype name", cmd, a))
        return false;
    if (_stricmp(a.c_str(), "character") == 0 || _stricmp(a.c_str(), "general") == 0)
        c.in.archetype = cm::Archetype::General;
    else if (_stricmp(a.c_str(), "static") == 0)
        c.in.archetype = cm::Archetype::Static;
    else if (_stricmp(a.c_str(), "simple") == 0)
        c.in.archetype = cm::Archetype::Simple;
    else
        return c.Fail(cmd.line, "unknown $modelarchetype \"" + a +
                                "\" (expected character/general/static/simple)");
    return true;
}

// Legacy bare flags replaced by $modelarchetype; last one wins.
bool CmdStaticProp(QcReader& c, const Token&) { c.in.archetype = cm::Archetype::Static; return true; }
bool CmdSimpleProp(QcReader& c, const Token&) { c.in.archetype = cm::Archetype::Simple; return true; }
bool CmdAutoCenter(QcReader& c, const Token&) { c.in.autoCenter = true; return true; }
bool CmdForceWriteVertexData(QcReader& c, const Token&) { c.in.forceWriteVertexData = true; return true; }
// $fitboneweights [poses] - 0 turns the fit off
bool CmdFitBoneWeights(QcReader& c, const Token& cmd) {
    int poses = lim::kWeightFitPoses;
    if (c.NextIsInt() && !c.WantInt("a pose count", cmd, poses))
        return false;
    if (poses < 0 || poses > lim::kMaxWeightFitPoses)
        return c.Fail(cmd.line, "$fitboneweights expects a pose count from 0 to " +
                                    std::to_string(lim::kMaxWeightFitPoses));
    c.in.fitBoneWeightPoses = poses;
    return true;
}

// $flexoptimize auto|on|off
bool CmdFlexOptimize(QcReader& c, const Token& cmd) {
    std::string mode;
    if (!c.WantOption("auto, on or off", cmd, mode))
        return false;
    if (_stricmp(mode.c_str(), "auto") == 0)
        c.in.flexOptimize = cm::FlexOptimize::Auto;
    else if (_stricmp(mode.c_str(), "on") == 0)
        c.in.flexOptimize = cm::FlexOptimize::On;
    else if (_stricmp(mode.c_str(), "off") == 0)
        c.in.flexOptimize = cm::FlexOptimize::Off;
    else
        return c.Fail(cmd.line, "unknown $flexoptimize \"" + mode + "\" (expected auto/on/off)");
    return true;
}

// $vtxformat <int> - which .vtx strip/stripgroup layout to write. 0 = legacy
// 27/25-byte headers (TF2/L4D2/GMod/HL2), 1 = full 35/33-byte headers with the
// topology fields (SFM/CS:GO/ASW+). The -vtxformat launch switch overrides it.
bool CmdVtxFormat(QcReader& c, const Token& cmd) {
    if (!c.WantInt("a vtx format (0 or 1)", cmd, c.in.vtxArchetype))
        return false;
    if (c.in.vtxArchetype != 0 && c.in.vtxArchetype != 1)
        return c.Fail(cmd.line, "unknown $vtxformat (expected 0 or 1)");
    return true;
}

// $dx80 - also write the DirectX 8 .dx80.vtx. Only honored at $vtxformat 0;
// archetype 1 (Alien Swarm+) never emits dx80. -dx80 forces this on too.
bool CmdDx80(QcReader& c, const Token&) { c.in.dx80 = true; return true; }

// $modelbudget { bones <n> materials <n> } - set the compile ceilings for this
// model. Braces are optional for a single field. The pulselimits.h values are both
// the defaults and the caps, so a budget only ever lowers a ceiling.
bool CmdModelBudget(QcReader& c, const Token& cmd) {
    const bool braced = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    if (braced)
        c.pos++;

    do {
        if (c.Eof())
            return c.Fail(cmd.line, cmd.text + (braced ? ": missing '}'"
                                                       : ": expects a budget name"));
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (braced && !t.quoted && t.text == "}")
            break;
        const std::string o = t.quoted ? std::string() : Lower(t.text);
        const Token sub{cmd.text + " " + t.text, t.line, false};

        int* dst = nullptr;
        int hard = 0;
        if (o == "bones") {
            dst = &c.in.budgetBones;
            hard = lim::kMaxBones;
        } else if (o == "materials") {
            dst = &c.in.budgetMaterials;
            hard = lim::kMaxSkins;
        } else {
            return c.Fail(t.line, cmd.text + ": invalid syntax \"" + t.text + "\"");
        }

        int value = 0;
        if (!c.WantInt("a count", sub, value))
            return false;
        if (value < 1 || value > hard)
            return c.Fail(t.line, cmd.text + " " + o + ": " + std::to_string(value) +
                                  " is out of range (1-" + std::to_string(hard) + ")");
        *dst = value;
    } while (braced);
    return true;
}

// $renderpass <name> selects the model's render pass.
// "none" makes the no-flag default authorable.
bool CmdRenderPass(QcReader& c, const Token& cmd) {
    std::string p;
    if (!c.WantOption("a render pass name", cmd, p))
        return false;
    if (_stricmp(p.c_str(), "none") == 0)
        c.in.renderPass = 0;
    else if (_stricmp(p.c_str(), "opaque") == 0)
        c.in.renderPass = 1;
    else if (_stricmp(p.c_str(), "mostlyopaque") == 0)
        c.in.renderPass = 2;
    else
        return c.Fail(cmd.line, "unknown $renderpass \"" + p +
                                "\" (expected none/opaque/mostlyopaque)");
    return true;
}

// Legacy bare flags replaced by $renderpass; last one wins.
bool CmdOpaque(QcReader& c, const Token&) { c.in.renderPass = 1; return true; }
bool CmdMostlyOpaque(QcReader& c, const Token&) { c.in.renderPass = 2; return true; }

// $setbindpose <file> <frame> [meshonly] [blockname <clip>] - bake the rest mesh
// and skeleton. The pose file contributes no geometry or materials.
bool CmdSetBindPose(QcReader& c, const Token& cmd) {
    std::string file;
    if (!c.Want("a pose source filename", cmd, file))
        return false;
    int frame = 0;
    if (!c.WantInt("a frame number", cmd, frame))
        return false;
    if (c.in.bindPoseSource)
        return c.Fail(cmd.line, "$setbindpose written twice");
    source::Source* src =
        LoadSource(c, file, cmd.line, /*morphSource=*/false, /*edit=*/nullptr,
                   source::LoadKind::Animation);
    if (!src)
        return false;
    c.in.bindPoseSource = src;
    c.in.bindPoseFrame = frame;
    while (!c.Eof() && c.Cur().line == cmd.line) {
        const std::string& o = c.Cur().text;
        if (_stricmp(o.c_str(), "meshonly") == 0) {
            c.in.bindPoseMeshOnly = true;
            ++c.pos;
            c.MarkOption();
        } else if (_stricmp(o.c_str(), "blockname") == 0) {
            ++c.pos;
            c.MarkOption();
            if (!c.Want("a source clip name", cmd, c.in.bindPoseClip))
                return false;
        } else {
            break;
        }
    }
    return true;
}

// $setflex <morph> <strength> - bake a fixed morph amount into the rest mesh.
bool CmdSetFlex(QcReader& c, const Token& cmd) {
    cm::CompileInput::FixedFlex fx;
    if (!c.Want("a morph name", cmd, fx.name))
        return false;
    if (!c.WantFloat("a strength", cmd, fx.value))
        return false;
    if (fx.value < 0.0f || fx.value > 1.0f)
        pulse::diag::WarnAtf({c.Path(), cmd.line}, "$setflex \"%s\" strength %g outside [0,1] - clamped",
                             fx.name.c_str(), fx.value);
    fx.line = cmd.line;
    c.in.fixedFlexes.push_back(std::move(fx));
    return true;
}

bool CmdSurfaceProp(QcReader& c, const Token& cmd) {
    return c.Want("a surface property name", cmd, c.in.surfaceprop);
}

// The token list shared by $contents and $jointcontents. Each token adds bits and may clear others;
// a bare number (decimal or 0x hex) sets raw bits. At least one token is required.
static bool ParseContentsTokens(QcReader& c, const Token& cmd, int& add, int& remove) {
    std::string tok;
    if (!c.Want("a contents value", cmd, tok))
        return false;
    add = 0;
    remove = 0;
    for (;;) {
        c.MarkOption();
        if (_stricmp(tok.c_str(), "solid") == 0) {
            add |= kContentsSolid;
        } else if (_stricmp(tok.c_str(), "grate") == 0) {
            add |= kContentsGrate;
            remove |= kContentsSolid;
        } else if (_stricmp(tok.c_str(), "ladder") == 0) {
            add |= kContentsLadder;
        } else if (_stricmp(tok.c_str(), "monster") == 0) {
            add |= kContentsMonster;
        } else if (_stricmp(tok.c_str(), "debris") == 0) {
            add |= kContentsDebris;
        } else if (_stricmp(tok.c_str(), "notsolid") == 0) {
            remove |= kContentsSolid;
        } else {
            char* end = nullptr;
            const long v = strtol(tok.c_str(), &end, 0);
            if (end == tok.c_str() || *end != '\0')
                return c.Fail(cmd.line, "unknown " + cmd.text + " value \"" + tok + "\"");
            add |= static_cast<int>(v);
        }
        if (c.AtCommand())
            break;
        tok = c.toks[c.pos++].text;
    }
    return true;
}

// $contents <token>... - what the model counts as for traces. The word starts
// at CONTENTS_SOLID, so "grate" (which removes solid) yields grate alone.
// Repeating the command accumulates onto the running word.
bool CmdContents(QcReader& c, const Token& cmd) {
    int add = 0, remove = 0;
    if (!ParseContentsTokens(c, cmd, add, remove))
        return false;
    c.in.contents = (c.in.contents | add) & ~remove;
    return true;
}

// $jointcontents <bone> <token>... - the same word for one bone and, through the parent walk in
// ApplyJointContents, its descendants. Unlike $contents each command starts fresh from
// CONTENTS_SOLID, and a second command for the same bone REPLACES the word.
bool CmdJointContents(QcReader& c, const Token& cmd) {
    std::string bone;
    if (!c.Want("a bone name", cmd, bone))
        return false;
    int add = 0, remove = 0;
    if (!ParseContentsTokens(c, cmd, add, remove))
        return false;
    const int word = (kContentsSolid | add) & ~remove;
    for (auto& jc : c.in.jointContents) {
        if (_stricmp(jc.first.c_str(), bone.c_str()) == 0) {
            jc.second = word;
            return true;
        }
    }
    c.in.jointContents.emplace_back(bone, word);
    return true;
}

// $jointsurfaceprop <bone> <surfaceprop> - the property for one bone and, via
// the parent walk in ApplyJointSurfaceProps, its descendants. Replaces any
// existing entry for the same bone.
bool CmdJointSurfaceProp(QcReader& c, const Token& cmd) {
    std::string bone, prop;
    if (!c.Want("a bone name", cmd, bone))
        return false;
    if (!c.Want("a surface property name", cmd, prop))
        return false;
    for (auto& js : c.in.jointSurfaceProps) {
        if (_stricmp(js.first.c_str(), bone.c_str()) == 0) {
            js.second = prop;
            return true;
        }
    }
    c.in.jointSurfaceProps.emplace_back(bone, prop);
    return true;
}

// $transformmodel [origin x y z] [angles x y z] [scale <float>]
//
// The whole modelmodifierlist transform in one command: translatemodel,
// rotatemodel and scale. Every clause is optional and they may appear in any
// order, so `$transformmodel origin 0 0 32` is complete on its own.
bool CmdTransformModel(QcReader& c, const Token& cmd) {
    bool any = false;
    while (!c.AtCommand()) {
        const Token& t = c.toks[c.pos++];
        c.MarkOption();
        // errors read "$transformmodel origin expects ..."
        const Token sub{cmd.text + " " + t.text, t.line, false};

        if (!t.quoted && IsOriginWord(t.text)) {
            float x = 0, y = 0, z = 0;
            if (!c.WantFloat("an X offset", sub, x) || !c.WantFloat("a Y offset", sub, y) ||
                !c.WantFloat("a Z offset", sub, z))
                return false;
            c.in.adjust = {x, y, z};
        } else if (!t.quoted && IsAnglesWord(t.text)) {
            // degrees, (pitch, yaw, roll) - the roll composes with the built-in
            // +90 yaw exactly like .pulsemdl's rotatemodel
            float x = 0, y = 0, z = 0;
            if (!c.WantFloat("a pitch", sub, x) || !c.WantFloat("a yaw", sub, y) ||
                !c.WantFloat("a roll", sub, z))
                return false;
            c.in.rotation = {x * pm::kDeg2Rad, y * pm::kDeg2Rad,
                             (z + 90.0f) * pm::kDeg2Rad};
            c.in.rotationSet = true;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "scale") == 0) {
            // scale is baked in as each DMX is read, so a source loaded before
            // this point would silently keep the old scale - refuse instead
            if (!c.in.sources.empty())
                return c.Fail(t.line, "$transformmodel scale must appear before the "
                                      "first $rendermesh or $sequence");
            if (!c.WantFloat("a scale", sub, c.in.scale))
                return false;
        } else {
            return c.Fail(t.line, "$transformmodel: expected origin, angles or scale, "
                                  "got \"" + t.text + "\"");
        }
        any = true;
    }
    if (!any)
        return c.Fail(cmd.line, "$transformmodel expects at least one of "
                                "origin, angles or scale");
    return true;
}

// $origin <x> <y> <z> [z rotation] Old-QC alias writing the same slots as $transformmodel
// origin/angles; last of the two in the script wins. The optional 4th value is a yaw in degrees,
// composed with the built-in +90 like $transformmodel angles.
bool CmdOrigin(QcReader& c, const Token& cmd) {
    float x = 0, y = 0, z = 0;
    if (!c.WantFloat("an X offset", cmd, x) || !c.WantFloat("a Y offset", cmd, y) ||
        !c.WantFloat("a Z offset", cmd, z))
        return false;
    c.in.adjust = {x, y, z};
    if (!c.AtCommand()) {
        float zrot = 0;
        if (!c.WantFloat("a Z rotation", cmd, zrot))
            return false;
        c.in.rotation = {0, 0, (zrot + 90.0f) * pm::kDeg2Rad};
        c.in.rotationSet = true;
    }
    return true;
}

// $scale <float> Old-QC alias for $transformmodel scale. Scale is baked as each source loads, so
// sources placed before this keep the previous scale (legacy g_currentscale per-file behavior) -
// warn, but do not stop; last write wins for later ones.
bool CmdScale(QcReader& c, const Token& cmd) {
    if (!c.WantFloat("a scale", cmd, c.in.scale))
        return false;
    if (!c.in.sources.empty())
        std::fprintf(stderr,
                     "warning: %s line %d: $scale after a source - sources loaded "
                     "before it keep the previous scale\n",
                     c.file.c_str(), cmd.line);
    return true;
}

// $upaxis <x|-x|y|-y|z|-z>: names the up direction of the art space so the compiler can rotate it
// into Source's Z-up space. It writes the same slot as $transformmodel angles, so whichever comes
// last wins. -x/-y are untested upstream, and z/-z both just leave the built-in +90 yaw.
bool CmdUpAxis(QcReader& c, const Token& cmd) {
    std::string axis;
    if (!c.WantOption("an axis", cmd, axis))
        return false;

    pm::RadianEuler r{0.0f, 0.0f, pm::kPiF / 2.0f};
    if (_stricmp(axis.c_str(), "x") == 0)
        r.y = pm::kPiF / 2.0f; // 90 about y moves x into z
    else if (_stricmp(axis.c_str(), "-x") == 0)
        r.y = -pm::kPiF / 2.0f;
    else if (_stricmp(axis.c_str(), "y") == 0)
        r.x = pm::kPiF / 2.0f; // 90 about x moves y into z
    else if (_stricmp(axis.c_str(), "-y") == 0)
        r.x = -pm::kPiF / 2.0f;
    else if (_stricmp(axis.c_str(), "z") != 0 && _stricmp(axis.c_str(), "-z") != 0)
        return c.Fail(cmd.line, "unknown $upaxis option: \"" + axis + "\"");

    c.in.rotation = r;
    c.in.rotationSet = true;
    return true;
}

bool CmdAmbientBoost(QcReader& c, const Token&) {
    c.in.ambientBoost = true;
    return true;
}

// $donotcastshadows: sets STUDIOHDR_FLAGS_DO_NOT_CAST_SHADOWS, no arguments.
bool CmdDoNotCastShadows(QcReader& c, const Token&) {
    c.in.doNotCastShadows = true;
    return true;
}

// $forcephonemecrossfade: sets STUDIOHDR_FLAGS_FORCE_PHONEME_CROSSFADE so the viseme check always
// spans two phonemes. No arguments.
bool CmdForcePhonemeCrossfade(QcReader& c, const Token&) {
    c.in.forcePhonemeCrossfade = true;
    return true;
}

// $noforcedfade: model never fades out from level/fallback distance settings.
bool CmdNoForcedFade(QcReader& c, const Token&) {
    c.in.noForcedFade = true;
    return true;
}

// $casttextureshadows: static prop casts alpha-channel texture shadows in VRAD.
bool CmdCastTextureShadows(QcReader& c, const Token&) {
    c.in.castTextureShadows = true;
    return true;
}

// $constantdirectionallight <scale>: light dot stored as a 0-255 byte.
bool CmdConstantDirectionalLight(QcReader& c, const Token& cmd) {
    float scale = 0.0f;
    if (!c.WantFloat("a scale", cmd, scale))
        return false;
    c.in.constDirLight = true;
    c.in.constDirLightDot = static_cast<uint8_t>(scale * 255.0f);
    return true;
}

// $skipboneinbbox: clears useBoneInBBox, so the auto-generated hitboxes (and the sequence boxes
// derived from them) grow from the bone's vertices alone instead of always containing the bone
// origin. No arguments, no effect when $hboxset is authored.
bool CmdSkipBoneInBBox(QcReader& c, const Token&) {
    c.in.skipBoneInBBox = true;
    return true;
}

// $bbox accepts six raw coordinates or declared render mesh names.
// Mesh bounds are calculated in model space during compilation.
bool CmdBBox(QcReader& c, const Token& cmd) {
    c.in.bboxMeshes.clear();
    if (!c.AtCommand()) {
        char* end = nullptr;
        const char* first = c.Cur().text.c_str();
        std::strtof(first, &end);
        if ((c.Cur().quoted && c.rendermeshes.count(c.Cur().text)) ||
            end == first || *end != '\0') {
            while (!c.AtCommand()) {
                const Token mesh = c.toks[c.pos++];
                auto it = c.rendermeshes.find(mesh.text);
                if (it == c.rendermeshes.end())
                    return c.Fail(mesh.line, "$bbox references unknown rendermesh \"" + mesh.text + "\"");
                if (it->second->vertex.empty())
                    return c.Fail(mesh.line, "$bbox references empty rendermesh \"" + mesh.text + "\"");
                c.in.bboxMeshes.push_back(it->second);
            }
            c.in.bboxSet = false;
            return true;
        }
    }
    if (!c.WantFloat("a min x", cmd, c.in.bbox[0].x) ||
        !c.WantFloat("a min y", cmd, c.in.bbox[0].y) ||
        !c.WantFloat("a min z", cmd, c.in.bbox[0].z) ||
        !c.WantFloat("a max x", cmd, c.in.bbox[1].x) ||
        !c.WantFloat("a max y", cmd, c.in.bbox[1].y) ||
        !c.WantFloat("a max z", cmd, c.in.bbox[1].z))
        return false;
    c.in.bboxSet = true;
    return true;
}

// $cbox <minx miny minz> <maxx maxy maxz>: the view clipping box. Zero unless given, which is what
// every stock model ships.
bool CmdCBox(QcReader& c, const Token& cmd) {
    if (!c.WantFloat("a min x", cmd, c.in.cbox[0].x) ||
        !c.WantFloat("a min y", cmd, c.in.cbox[0].y) ||
        !c.WantFloat("a min z", cmd, c.in.cbox[0].z) ||
        !c.WantFloat("a max x", cmd, c.in.cbox[1].x) ||
        !c.WantFloat("a max y", cmd, c.in.cbox[1].y) ||
        !c.WantFloat("a max z", cmd, c.in.cbox[1].z))
        return false;
    c.in.cboxSet = true;
    return true;
}

// $illumposition <x> <y> <z> [<bone>]: the point the engine samples the lighting environment at,
// instead of sequence 0's box center. Neither form is scaled by $transformmodel - like $bbox the
// numbers are taken as written.
//
// Bone-less, the point is static and gets stock studiomdl's source -> model swizzle, which is the
// default rotatemodel (+90 yaw) applied to it. With a bone the numbers are bone space and the
// command also emits a rigid "__illumPosition" attachment, which the header then points at so the
// position follows that bone.
bool CmdIllumPosition(QcReader& c, const Token& cmd) {
    if (c.in.illumpositionSet)
        return c.Fail(cmd.line, "duplicate $illumposition");

    pm::Vector3 pos;
    if (!c.WantFloat("an X position", cmd, pos.x) ||
        !c.WantFloat("a Y position", cmd, pos.y) ||
        !c.WantFloat("a Z position", cmd, pos.z))
        return false;

    std::string bone;
    if (!c.AtCommand())
        bone = c.toks[c.pos++].text;
    if (!c.AtCommand())
        return c.Fail(cmd.line, "$illumposition: unexpected \"" + c.Cur().text + "\"");

    return ApplyIllumPosition(c, cmd.line, pos, bone);
}

// $eyeposition <x> <y> <z> [autoheight]: the ideal eye point, used by the engine to aim eyes and by
// tools as the view origin. Same source -> model swizzle as the static $illumposition, but this one
// IS scaled by $scale, which the compile stage applies. `autoheight` derives Z from the eyeballs
// (rounded mean of their |z|) and treats the authored Z as an offset from it.
bool CmdEyePosition(QcReader& c, const Token& cmd) {
    pm::Vector3 pos;
    if (!c.WantFloat("an X position", cmd, pos.x) ||
        !c.WantFloat("a Y position", cmd, pos.y) ||
        !c.WantFloat("a Z position", cmd, pos.z))
        return false;
    c.in.eyeposition = {-pos.y, pos.x, pos.z};
    if (!c.AtCommand() && !c.Cur().quoted &&
        _stricmp(c.Cur().text.c_str(), "autoheight") == 0) {
        c.pos++;
        c.MarkOption();
        c.in.eyepositionAutoHeight = true;
    }
    return true;
}

// $maxeyedeflection <degrees>: how far off center the eyes may turn before the head takes over.
// Stored as its cosine; 0 means the engine's own cos(30) default.
bool CmdMaxEyeDeflection(QcReader& c, const Token& cmd) {
    float deg;
    if (!c.WantFloat("an angle in degrees", cmd, deg))
        return false;
    c.in.maxEyeDeflection = std::cos(DegToRad(deg));
    return true;
}

} // namespace pulse::loader::detail
