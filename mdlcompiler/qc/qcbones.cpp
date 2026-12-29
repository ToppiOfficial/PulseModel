// qcbones.cpp - attachments, bone markup, procedural bones and hitboxes.

#include "qc/qccommands.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/dependencies.h"
#include "common/diagnostic.h"
#include "math/math.h"
#include "pathcompat.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// The rotation whose X points along `x` and whose Z is as close to `z` as a right angle to X allows.
// False when an axis is zero or the two are parallel.
static bool RotationFromXZ(const pm::Vector3& x, const pm::Vector3& z, pm::matrix3x4& out) {
    const auto dot = [](const pm::Vector3& a, const pm::Vector3& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    };
    const auto unit = [&dot](const pm::Vector3& v, pm::Vector3& result) {
        const float length = std::sqrt(dot(v, v));
        if (!(length > 1e-6f)) return false;
        result = {v.x / length, v.y / length, v.z / length};
        return true;
    };

    pm::Vector3 forward, up;
    if (!unit(x, forward) || !unit(z, up))
        return false;
    const float along = dot(up, forward);
    if (!unit({up.x - along * forward.x, up.y - along * forward.y, up.z - along * forward.z}, up))
        return false;

    const pm::Vector3 left{up.y * forward.z - up.z * forward.y, up.z * forward.x - up.x * forward.z,
                           up.x * forward.y - up.y * forward.x};
    out = pm::matrix3x4{{{forward.x, left.x, up.x, 0.0f},
                         {forward.y, left.y, up.y, 0.0f},
                         {forward.z, left.z, up.z, 0.0f}}};
    return true;
}

// $attachment <name> [inherit <name>] [bone <name>] [origin x y z] [angles x y z]
//                    [rigid] [absolute] [world_align]
//                    [flexgroup <n>]... [flexmorph <n>]... [material <n>]...
//
// `inherit <name>` seeds every setting from an earlier attachment; any clause
// after it overrides. Put it first.
//
// Also accepts the legacy studiomdl positional form: $attachment <name> <bone> [<x> <y> <z>]
// [absolute] [rigid] [rotate p y r] telling the two apart is a peek: a token after the name that is
// not a clause keyword is the parent bone. `position` and `rotate` are aliases of `origin` and
// `angles`.
//
// Everything after the name is optional and order-independent. A missing
// origin/angles is (0,0,0). With no `bone` clause the attachment is tied to
// MODEL space: it is flagged absolute and the compile stage anchors it to the
// model's root bone.
//
// The three selector clauses repeat and replace stock studiomdl's separate $attachmentbyverts: they
// average the position of every vertex they match, origin becomes an offset from that average, and
// a bone-less attachment takes the bone those vertices weight to most (attachments.cpp,
// GenerateVertexAveragedAttachments).
bool CmdAttachment(QcReader& c, const Token& cmd) {
    QcReader::PendingAttachment a;
    if (!c.Want("a name", cmd, a.name))
        return false;

    static const char* kClauses[] = {
        "inherit", "bone",   "origin",   "position",  "offset",  "angles",    "rotation", "rotate",
        "rigid",   "absolute", "world_align", "flexgroup", "flexmorph", "material",
        "x_and_z_axes"};
    auto isClause = [](const Token& t) {
        if (t.quoted)
            return false;
        for (const char* k : kClauses)
            if (_stricmp(t.text.c_str(), k) == 0)
                return true;
        return false;
    };

    // legacy positional head: <bone> [<x> <y> <z>], then the same option loop.
    // The offset is optional here so a legacy bone can still take the modern
    // `origin`/`position` clause instead.
    if (!c.AtCommand() && !isClause(c.Cur())) {
        const Token sub{cmd.text + " \"" + a.name + "\"", c.Cur().line, false};
        if (!c.Want("a bone name", sub, a.bone))
            return false;
        if (!c.AtCommand() && !isClause(c.Cur())) {
            if (!c.WantFloat("an X offset", sub, a.origin.x) ||
                !c.WantFloat("a Y offset", sub, a.origin.y) ||
                !c.WantFloat("a Z offset", sub, a.origin.z))
                return false;
        }
    }

    while (!c.AtCommand()) {
        const Token& t = c.toks[c.pos++];
        c.MarkOption();
        const Token sub{cmd.text + " " + t.text, t.line, false};

        if (!t.quoted && _stricmp(t.text.c_str(), "inherit") == 0) {
            // copy an already-defined attachment as the base; later clauses
            // override. Place `inherit` before any clause you want to change.
            std::string src;
            if (!c.Want("an attachment name", sub, src))
                return false;
            auto it = std::find_if(c.attachments.begin(), c.attachments.end(),
                                   [&](const QcReader::PendingAttachment& p) {
                                       return p.filled &&
                                              _stricmp(p.name.c_str(), src.c_str()) == 0;
                                   });
            std::string keep = std::move(a.name);
            if (it != c.attachments.end()) {
                a = *it;
            } else {
                auto source = std::find_if(c.in.attachments.begin(), c.in.attachments.end(),
                                          [&](const cm::Attachment& p) {
                                              return _stricmp(p.name.c_str(), src.c_str()) == 0;
                                          });
                if (source == c.in.attachments.end())
                    return c.Fail(t.line, "$attachment \"" + keep +
                                          "\": inherit source \"" + src + "\" not defined above");
                a = QcReader::PendingAttachment{};
                a.bone = source->bonename;
                a.type = source->type & ~(cm::kAttachIsFromSource | cm::kAttachIsDeclared);
                a.flags = source->flags;
                a.inheritedLocal = source->local;
                a.hasInheritedLocal = true;
                a.anglesDeg = pm::MatrixAnglesDeg(source->local);
                a.flexgroups = source->flexgroups;
                a.flexmorphs = source->flexmorphs;
                a.materials = source->materials;
            }
            a.name = std::move(keep);
        } else if (!t.quoted && _stricmp(t.text.c_str(), "bone") == 0) {
            if (!c.Want("a bone name", sub, a.bone))
                return false;
        } else if (!t.quoted &&
                   (IsOriginWord(t.text) || _stricmp(t.text.c_str(), "offset") == 0)) {
            if (!c.WantFloat("an X offset", sub, a.origin.x) ||
                !c.WantFloat("a Y offset", sub, a.origin.y) ||
                !c.WantFloat("a Z offset", sub, a.origin.z))
                return false;
            a.hasOriginOverride = true;
        } else if (!t.quoted && (IsAnglesWord(t.text) || _stricmp(t.text.c_str(), "rotate") == 0)) {
            // Read up to 3 values; omitted components keep their inherited
            // angles or the zero default.
            for (float* d : {&a.anglesDeg.x, &a.anglesDeg.y, &a.anglesDeg.z}) {
                if (c.AtCommand())
                    break;
                const std::string& s = c.Cur().text;
                try {
                    size_t used = 0;
                    const float v = std::stof(s, &used);
                    if (used != s.size())
                        break;
                    *d = v;
                    c.pos++;
                } catch (const std::exception&) {
                    break;
                }
            }
            a.hasAngles = true;
            a.hasAxes = false;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "x_and_z_axes") == 0) {
            pm::Vector3 x, z;
            if (!WantVec3(c, sub, x) || !WantVec3(c, sub, z))
                return false;
            if (!RotationFromXZ(x, z, a.axes))
                return c.Fail(t.line, "$attachment \"" + a.name +
                                      "\": x_and_z_axes needs two axes that are not zero or parallel");
            a.hasAxes = true;
            a.hasAngles = false;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "rigid") == 0) {
            a.type |= cm::kAttachIsRigid;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "absolute") == 0) {
            a.type |= cm::kAttachIsAbsolute;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "world_align") == 0) {
            a.flags |= cm::kAttachFlagWorldAlign;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "flexgroup") == 0) {
            a.flexgroups.emplace_back();
            if (!c.Want("a flex group name", sub, a.flexgroups.back()))
                return false;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "flexmorph") == 0) {
            a.flexmorphs.emplace_back();
            if (!c.Want("a morph name", sub, a.flexmorphs.back()))
                return false;
        } else if (!t.quoted && _stricmp(t.text.c_str(), "material") == 0) {
            a.materials.emplace_back();
            if (!c.Want("a material name", sub, a.materials.back()))
                return false;
        } else {
            return c.Fail(t.line, "$attachment \"" + a.name +
                                  "\": expected inherit, bone, origin/position/offset, "
                                  "angles/rotation/rotate, x_and_z_axes, rigid, absolute, "
                                  "world_align, flexgroup, flexmorph or material, got \"" +
                                  t.text + "\"");
        }
    }

    return ApplyAttachment(c, std::move(a));
}

// $declareattachment <name>: reserve an ordering slot so this attachment's final index is pinned
// here, the same idea as $declaresequence. A later $attachment of the same name, or a DMX source
// attachment imported by $datamodeljoints, fills the slot in place - that is the only way to sit a
// DMX attachment between two scripted ones. Useful when a game or mod addresses attachments by
// index instead of by name. A slot nothing ever fills is dropped with a warning.
bool CmdDeclareAttachment(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    ApplyDeclareAttachment(c, std::move(name));
    return true;
}

// ---------------------------------------------------------------------------
// Bone structure - $definebone and the collapse markup, stock syntax 1:1.
// ---------------------------------------------------------------------------

// $bonecullmethod <name> - bone_cull_type; replaces QC's $nocollapsebones (= none).
// "skinned" is aggressive that also keeps every vertex-weighted bone.
// $alwayscollapse overrules "none" and "skinned" per bone.
bool CmdBoneCullMethod(QcReader& c, const Token& cmd) {
    std::string m;
    if (!c.WantOption("a cull method name", cmd, m))
        return false;
    if (_stricmp(m.c_str(), "aggressive") == 0)
        c.in.boneCullType = cm::BoneCullType::Aggressive;
    else if (_stricmp(m.c_str(), "leafonly") == 0)
        c.in.boneCullType = cm::BoneCullType::LeafOnly;
    else if (_stricmp(m.c_str(), "none") == 0)
        c.in.boneCullType = cm::BoneCullType::None;
    else if (_stricmp(m.c_str(), "skinned") == 0)
        c.in.boneCullType = cm::BoneCullType::Skinned;
    else
        return c.Fail(cmd.line, "unknown $bonecullmethod \"" + m +
                                "\" (expected aggressive/leafonly/none/skinned)");
    return true;
}

// $collapsebones: accepted for stock QCs. Bone collapse is on by default and $bonecullmethod
// is what changes it, so this does nothing.
bool CmdCollapseBones(QcReader&, const Token&) { return true; }

// $skinnedLODs: accepted for stock QCs. A LOD mesh always keeps its own weights here.
bool CmdSkinnedLods(QcReader&, const Token&) { return true; }

// $realignbones: realign every single-child bone chain so each bone points at its child. Skips
// $definebone bones given a realign pair.
bool CmdRealignBones(QcReader& c, const Token&) {
    c.in.realignBones = true;
    return true;
}

// $lockbonelengths: stop source animation from stretching bones - every frame gets the bind-pose
// local translation back, and each ik chain is re-solved so its end bone stays where the animation
// put it.
bool CmdLockBoneLengths(QcReader& c, const Token&) {
    c.in.lockBoneLengths = true;
    return true;
}

// $limitrotation <bone> [sequence names...]: stock studiomdl accepts the sequence names but
// calculates the alignment from every eligible animation.
bool CmdLimitRotation(QcReader& c, const Token& cmd) {
    std::string bone;
    if (!c.Want("a bone name", cmd, bone))
        return false;
    c.in.limitRotationBones.push_back(std::move(bone));
    while (!c.Eof() && c.Cur().line == cmd.line)
        c.pos++;
    return true;
}

// $root <bone>: the bone motion extraction, $alignto and $angle work from. Resolved after the bone
// table exists; unknown falls back to bone 0.
bool CmdRoot(QcReader& c, const Token& cmd) {
    return c.Want("a bone name", cmd, c.in.primaryRootBone);
}

// $unlockdefinebones: flips the default lock state for every $definebone after it. An unlocked bone
// is appended AFTER the source union instead of replacing a source bone's bind pose.
bool CmdUnlockDefineBones(QcReader& c, const Token&) {
    c.unlockDefineBones = true;
    return true;
}

// $definebone <name> <parent> [locked|unlocked] <x y z> <p y r> [<x y z> <p y r>] The optional
// second sextet is the realign transform; supplying it marks the bone pre-aligned, so RealignBones
// leaves it alone.
bool CmdDefineBone(QcReader& c, const Token& cmd) {
    cm::ImportBone ib;
    if (!c.Want("a bone name", cmd, ib.name) ||
        !c.Want("a parent name (\"\" for a root bone)", cmd, ib.parent))
        return false;

    ib.bUnlocked = c.unlockDefineBones;
    if (!c.AtCommand() && !c.Cur().quoted) {
        if (_stricmp(c.Cur().text.c_str(), "unlocked") == 0) {
            ib.bUnlocked = true;
            c.pos++;
            c.MarkOption();
        } else if (_stricmp(c.Cur().text.c_str(), "locked") == 0) {
            ib.bUnlocked = false;
            c.pos++;
            c.MarkOption();
        }
    }

    // position + (pitch, yaw, roll) degrees -> a bind-pose matrix
    auto sextet = [&](pm::matrix3x4& out) {
        pm::Vector3 pos, rotDeg;
        if (!c.WantFloat("an X position", cmd, pos.x) ||
            !c.WantFloat("a Y position", cmd, pos.y) ||
            !c.WantFloat("a Z position", cmd, pos.z) ||
            !c.WantFloat("a pitch", cmd, rotDeg.x) ||
            !c.WantFloat("a yaw", cmd, rotDeg.y) ||
            !c.WantFloat("a roll", cmd, rotDeg.z))
            return false;
        pm::AngleMatrixDeg(rotDeg, out);
        out.m[0][3] = pos.x;
        out.m[1][3] = pos.y;
        out.m[2][3] = pos.z;
        return true;
    };

    if (!sextet(ib.rawLocal))
        return false;
    if (!c.AtCommand()) {
        ib.bPreAligned = true;
        if (!sextet(ib.srcRealign))
            return false;
    }

    return ApplyDefineBone(c, cmd.line, std::move(ib));
}

// One or more bone names on the command line - the tagging commands all take a
// list so the same command need not be repeated per bone.
static bool WantBoneNames(QcReader& c, const Token& cmd, std::vector<std::string>& names) {
    std::string first;
    if (!c.Want("a bone name", cmd, first))
        return false;
    names.push_back(std::move(first));
    while (!c.AtCommand())
        names.push_back(c.toks[c.pos++].text);
    return true;
}

// $bonemerge <bone>...: tag BONE_USED_BY_BONE_MERGE so the bone survives the cull and a bonemerged
// child model can find it.
bool CmdBoneMerge(QcReader& c, const Token& cmd) {
    std::vector<std::string> names;
    if (!WantBoneNames(c, cmd, names))
        return false;
    for (const std::string& n : names)
        FindOrAddMarkup(c, n).isBonemerge = true;
    return true;
}

// $donotcollapse <bone>...: force-keep the bones. Beats $alwayscollapse.
bool CmdDoNotCollapse(QcReader& c, const Token& cmd) {
    std::vector<std::string> names;
    if (!WantBoneNames(c, cmd, names))
        return false;
    for (const std::string& n : names)
        FindOrAddMarkup(c, n).doNotCollapse = true;
    return true;
}

bool CmdRealignBone(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a bone name", cmd, name)) return false;

    cm::BoneRealignEdit edit;
    edit.line = cmd.line;
    while (!c.AtCommand()) {
        const Token option = c.toks[c.pos++];
        c.MarkOption();
        const std::string word = Lower(option.text);
        if (!option.quoted && (IsOriginWord(word) || IsAnglesWord(word))) {
            const bool origin = IsOriginWord(word);
            bool& present = origin ? edit.hasOrigin : edit.hasAngles;
            if (present) return c.Fail(option.line, "$realignbone: " + word + " written twice");

            pm::Vector3& value = origin ? edit.origin : edit.angles;
            if (!c.WantFloat("an X value", option, value.x) ||
                !c.WantFloat("a Y value", option, value.y) ||
                !c.WantFloat("a Z value", option, value.z))
                return false;
            if (!std::isfinite(value.x) || !std::isfinite(value.y) || !std::isfinite(value.z))
                return c.Fail(option.line, "$realignbone: " + word + " must be finite");
            present = true;
        } else if (!option.quoted && word == "worldaxes") {
            edit.worldAxes = true;
        } else if (!option.quoted && word == "absolute") {
            edit.absolute = true;
        } else if (!option.quoted && word == "ignoreanimation") {
            edit.ignoreAnimation = true;
        } else if (!option.quoted && word == "affectchildren") {
            edit.affectChildren = true;
        } else {
            return c.Fail(option.line, "$realignbone: unknown option \"" + option.text + "\"");
        }
    }

    return ApplyRealignBone(c, cmd.line, name, edit);
}

bool CmdNoRealign(QcReader& c, const Token& cmd) {
    std::vector<std::string> names;
    if (!WantBoneNames(c, cmd, names))
        return false;

    for (const std::string& n : names) {
        cm::BoneMarkup& markup = FindOrAddMarkup(c, n);
        markup.noRealign = true;
        markup.realigns.clear();
    }
    return true;
}

// $renamebone <bone> <new name>: rename a bone in the finished output. Applied
// after every other pass, so the rest of the script keeps naming the source bone.
bool CmdRenameBone(QcReader& c, const Token& cmd) {
    std::string from, to;
    if (!c.Want("a bone name", cmd, from) ||
        !c.Want("a replacement bone name", cmd, to))
        return false;
    c.in.boneRenames.emplace_back(std::move(from), std::move(to));
    return true;
}

// $alwayscollapse <bone>...: force-collapse the bones even when something would normally keep them.
bool CmdAlwaysCollapse(QcReader& c, const Token& cmd) {
    std::vector<std::string> names;
    if (!WantBoneNames(c, cmd, names))
        return false;
    for (std::string& n : names)
        c.in.alwaysCollapse.push_back(std::move(n));
    return true;
}

// $hierarchy <child> <parent>: reparent a bone. Applied once the global bone table exists, so it
// can join two source skeletons that were exported apart. A quoted empty parent makes the child a
// root bone.
bool CmdHierarchy(QcReader& c, const Token& cmd) {
    cm::CompileInput::ForcedHierarchy fh;
    if (!c.Want("a bone name", cmd, fh.child) ||
        !c.Want("a parent bone name", cmd, fh.parent))
        return false;
    c.in.forcedHierarchy.push_back(std::move(fh));
    return true;
}

// ---------------------------------------------------------------------------
// Procedural bones - $jigglebone, $driverbone and the legacy $proceduralbones
// VRD file. The driven bone is tagged BONE_ALWAYS_PROCEDURAL by the compile
// stage: the engine owns its pose, so it survives the collapse and carries no
// animation data.
// ---------------------------------------------------------------------------

bool WantOpenBrace(QcReader& c, const Token& cmd, const std::string& what) {
    if (c.AtCommand() || c.Cur().quoted || c.Cur().text != "{")
        return c.Fail(cmd.line, what + ": missing '{'");
    c.pos++;
    return true;
}

static bool WantDegrees(QcReader& c, const Token& cmd, float& outRad) {
    float deg = 0.0f;
    if (!c.WantFloat("an angle in degrees", cmd, deg))
        return false;
    outRad = DegToRad(deg);
    return true;
}

// stiffness AND damping both clamp to [0,1000] (ParseJiggleDamping's tighter range is never
// actually called)
static bool WantStiffness(QcReader& c, const Token& cmd, float& out) {
    float v = 0.0f;
    if (!c.WantFloat("a stiffness value", cmd, v))
        return false;
    out = v < 0.0f ? 0.0f : (v > 1000.0f ? 1000.0f : v);
    return true;
}

// ParseCommonJiggle - the options every subsection but `is_boing` accepts.
// 1 = consumed, 0 = not a common option, -1 = parse error.
static int ParseCommonJiggle(QcReader& c, const Token& cmd, const std::string& o, cm::JiggleBone& jb) {
    auto num = [&](const char* what, float& dst) { return c.WantFloat(what, cmd, dst) ? 1 : -1; };
    if (o == "tip_mass") return num("a tip mass", jb.tipMass);
    if (o == "length") return num("a length", jb.length);
    if (o == "yaw_friction") return num("a yaw friction", jb.yawFriction);
    if (o == "yaw_bounce") return num("a yaw bounce", jb.yawBounce);
    if (o == "pitch_friction") return num("a pitch friction", jb.pitchFriction);
    if (o == "pitch_bounce") return num("a pitch bounce", jb.pitchBounce);
    if (o == "angle_constraint") {
        jb.flags |= cm::kJiggleHasAngleConstraint;
        return WantDegrees(c, cmd, jb.angleLimit) ? 1 : -1;
    }
    if (o == "yaw_constraint") {
        jb.flags |= cm::kJiggleHasYawConstraint;
        return WantDegrees(c, cmd, jb.minYaw) && WantDegrees(c, cmd, jb.maxYaw) ? 1 : -1;
    }
    if (o == "pitch_constraint") {
        jb.flags |= cm::kJiggleHasPitchConstraint;
        return WantDegrees(c, cmd, jb.minPitch) && WantDegrees(c, cmd, jb.maxPitch) ? 1 : -1;
    }
    return 0;
}

// one is_flexible / is_rigid / has_base_spring / is_boing block. The flags the
// section itself implies are set by the caller, before the '{'.
static bool ParseJiggleSection(QcReader& c, const Token& cmd, const std::string& sect, cm::JiggleBone& jb) {
    const std::string where = "$jigglebone:" + sect;
    if (!WantOpenBrace(c, cmd, where))
        return false;

    const bool boing = sect == "is_boing";
    const bool flexible = sect == "is_flexible";
    const bool baseSpring = sect == "has_base_spring";

    while (true) {
        if (c.AtCommand())
            return c.Fail(cmd.line, where + ": missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            return true;
        const std::string o = Lower(t.text);
        const Token sub{where + " " + t.text, t.line, false};

        bool handled = true;
        if (flexible) {
            if (o == "yaw_stiffness") { if (!WantStiffness(c, sub, jb.yawStiffness)) return false; }
            else if (o == "yaw_damping") { if (!WantStiffness(c, sub, jb.yawDamping)) return false; }
            else if (o == "pitch_stiffness") { if (!WantStiffness(c, sub, jb.pitchStiffness)) return false; }
            else if (o == "pitch_damping") { if (!WantStiffness(c, sub, jb.pitchDamping)) return false; }
            else if (o == "along_stiffness") { if (!WantStiffness(c, sub, jb.alongStiffness)) return false; }
            else if (o == "along_damping") { if (!WantStiffness(c, sub, jb.alongDamping)) return false; }
            else if (o == "allow_length_flex") jb.flags &= ~cm::kJiggleHasLengthConstraint;
            else handled = false;
        } else if (baseSpring) {
            if (o == "stiffness") { if (!WantStiffness(c, sub, jb.baseStiffness)) return false; }
            else if (o == "damping") { if (!WantStiffness(c, sub, jb.baseDamping)) return false; }
            else if (o == "base_mass") { if (!c.WantFloat("a base mass", sub, jb.baseMass)) return false; }
            else if (o == "left_constraint") {
                if (!c.WantFloat("a minimum", sub, jb.baseMinLeft) ||
                    !c.WantFloat("a maximum", sub, jb.baseMaxLeft)) return false;
            } else if (o == "left_friction") {
                if (!c.WantFloat("a friction", sub, jb.baseLeftFriction)) return false;
            } else if (o == "up_constraint") {
                if (!c.WantFloat("a minimum", sub, jb.baseMinUp) ||
                    !c.WantFloat("a maximum", sub, jb.baseMaxUp)) return false;
            } else if (o == "up_friction") {
                if (!c.WantFloat("a friction", sub, jb.baseUpFriction)) return false;
            } else if (o == "forward_constraint") {
                if (!c.WantFloat("a minimum", sub, jb.baseMinForward) ||
                    !c.WantFloat("a maximum", sub, jb.baseMaxForward)) return false;
            } else if (o == "forward_friction") {
                if (!c.WantFloat("a friction", sub, jb.baseForwardFriction)) return false;
            } else handled = false;
        } else if (boing) {
            if (o == "impact_speed") { if (!c.WantFloat("a speed", sub, jb.boingImpactSpeed)) return false; }
            else if (o == "impact_angle") { // stored as a cosine
                float deg = 0.0f;
                if (!c.WantFloat("an angle in degrees", sub, deg)) return false;
                jb.boingImpactAngle = std::cos(DegToRad(deg));
            }
            else if (o == "damping_rate") { if (!c.WantFloat("a damping rate", sub, jb.boingDampingRate)) return false; }
            else if (o == "frequency") { if (!c.WantFloat("a frequency", sub, jb.boingFrequency)) return false; }
            else if (o == "amplitude") { if (!c.WantFloat("an amplitude", sub, jb.boingAmplitude)) return false; }
            else handled = false;
        } else {
            handled = false; // is_rigid takes only the common options
        }

        // is_boing is the one section that does NOT fall through to the common options
        if (!handled && !boing) {
            const int r = ParseCommonJiggle(c, sub, o, jb);
            if (r < 0) return false;
            handled = r > 0;
        }
        if (!handled)
            return c.Fail(t.line, where + ": invalid syntax \"" + t.text + "\"");
    }
}

// $jigglebone <bone> { is_flexible|is_rigid|has_base_spring|is_boing { ... } }. Re-declaring a bone
// overwrites its definition in place.
bool CmdJiggleBone(QcReader& c, const Token& cmd) {
    cm::JiggleBone jb;
    if (!c.Want("a bone name", cmd, jb.bonename))
        return false;
    if (!WantOpenBrace(c, cmd, "$jigglebone"))
        return false;

    while (true) {
        if (c.AtCommand())
            return c.Fail(cmd.line, "$jigglebone: missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            break;
        const std::string sect = Lower(t.text);
        if (sect == "is_flexible")
            jb.flags |= cm::kJiggleIsFlexible | cm::kJiggleHasLengthConstraint;
        else if (sect == "is_rigid")
            jb.flags |= cm::kJiggleIsRigid | cm::kJiggleHasLengthConstraint;
        else if (sect == "has_base_spring")
            jb.flags |= cm::kJiggleHasBaseSpring;
        else if (sect == "is_boing") {
            jb.flags |= cm::kJiggleIsBoing;
            // seeded only here, matching where ParseBoingJiggle seeds them - a non-boing jigglebone
            // writes zeros. 0.7071f is stock studiomdl's literal, NOT cos(45 deg), and the two
            // differ in the .mdl bytes.
            jb.boingImpactSpeed = 100.0f;
            jb.boingImpactAngle = 0.7071f;
            jb.boingDampingRate = 0.25f;
            jb.boingFrequency = 30.0f;
            jb.boingAmplitude = 0.35f;
        } else
            return c.Fail(t.line, "$jigglebone: invalid syntax \"" + t.text + "\"");

        if (!ParseJiggleSection(c, cmd, sect, jb))
            return false;
    }

    return ApplyJiggleBone(c, cmd.line, std::move(jb));
}

// $driverbone <helper> <driver> [local|absolute] [poseanim <file>] {
//     basepos <x y z>                                        optional, default 0
//     trigger <tolerance> <driver rot x y z> <helper rot x y z> <helper pos x y z>
//     ...
// }
// The inline replacement for a VRD quatinterp helper. Both rotations are
// RadianEuler degrees (x=roll, y=pitch, z=yaw), NOT a QAngle - they go into
// AngleQuaternion unpermuted, exactly like the <trigger> line they mirror.
//
// `absolute` (the default, and the VRD's own convention) reads the helper pose
// as parent-relative in full: an all-zero trigger puts the bone AT its parent's
// origin and basepos has to carry the bind pose.
// `local` reads the driver rotation and the helper pose as DELTAS from their
// bind poses, which MapProceduralBones folds in once the skeleton is final - an
// all-zero trigger is the rest pose and basepos is a plain shared offset.
// Governs `trigger` lines only.
//
// `influence_input <f>` (default 1, > 0) scales the driver's rotation from its bind
// pose before the triggers are tested; `influence_output <f>` (default 1, >= 0)
// scales the helper pose from its bind pose. Both apply to every trigger.
//
// Both rotations and the position can also be sampled out of an animation named
// by `poseanim <file>`:
//     posetrigger <tolerance> <frame>
// reads the driver's and the helper's local pose from that frame. A frame is
// parent-relative in full, so a `posetrigger` is always absolute no matter the
// block mode - one block can mix local `trigger`s with sampled ones.
bool CmdDriverBone(QcReader& c, const Token& cmd) {
    cm::ProceduralBone pb;
    if (!c.Want("a helper bone name", cmd, pb.helpername) ||
        !c.Want("a driver bone name", cmd, pb.drivername))
        return false;

    std::string poseFile;
    int poseLine = cmd.line;
    bool blockAbsolute = true; // governs `trigger` lines only

    // anything between the names and the '{' has to be the mode or `poseanim
    // <file>` - a typo would otherwise surface as a confusing "missing '{'"
    while (!c.AtCommand() && !c.Cur().quoted && c.Cur().text != "{") {
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const std::string o = Lower(t.text);
        if (o == "poseanim") {
            const Token sub{"$driverbone poseanim", t.line, false};
            if (!c.Want("an animation file", sub, poseFile))
                return false;
            poseLine = t.line;
            continue;
        }
        if (o != "local" && o != "absolute")
            return c.Fail(t.line, "$driverbone: expected local, absolute, poseanim "
                                  "or '{', got \"" + t.text + "\"");
        blockAbsolute = o == "absolute";
    }
    if (!WantOpenBrace(c, cmd, "$driverbone"))
        return false;

    // held raw until the block closes, so basepos is order-independent
    struct Raw {
        Token at;
        float tol = 0.0f;
        pm::Vector3 driverRot, helperRot, pos;
        int frame = -1; // >= 0: sample the pose file instead
    };
    std::vector<Raw> raw;
    pm::Vector3 basepos{};

    while (true) {
        if (c.AtCommand())
            return c.Fail(cmd.line, "$driverbone: missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            break;
        const std::string o = t.quoted ? std::string() : Lower(t.text);

        if (o == "posetrigger") {
            const Token sub{"$driverbone posetrigger", t.line, false};
            Raw r{sub};
            if (!c.WantFloat("a tolerance in degrees", sub, r.tol) ||
                !c.WantInt("a frame", sub, r.frame))
                return false;
            if (r.frame < 0)
                return c.Fail(t.line, "$driverbone posetrigger: frame must be >= 0");
            raw.push_back(std::move(r));
            continue;
        }
        if (o == "basepos") {
            const Token sub{"$driverbone basepos", t.line, false};
            if (!c.WantFloat("an X offset", sub, basepos.x) ||
                !c.WantFloat("a Y offset", sub, basepos.y) ||
                !c.WantFloat("a Z offset", sub, basepos.z))
                return false;
            continue;
        }
        if (o == "influence_input" || o == "influence_output") {
            const Token sub{"$driverbone " + o, t.line, false};
            float& f = o == "influence_input" ? pb.influenceInput : pb.influenceOutput;
            if (!c.WantFloat("a strength", sub, f))
                return false;
            if (o == "influence_input" ? f <= 0.0f : f < 0.0f)
                return c.Fail(t.line, "$driverbone " + o + " must be " +
                                      (o == "influence_input" ? "> 0" : ">= 0"));
            continue;
        }
        if (o != "trigger")
            return c.Fail(t.line, "$driverbone: expected trigger, posetrigger, basepos, "
                                  "influence_input, influence_output or '}', got \"" +
                                  t.text + "\"");

        const Token sub{"$driverbone trigger", t.line, false};
        Raw r{sub};
        if (!c.WantFloat("a tolerance in degrees", sub, r.tol) ||
            !c.WantFloat("a driver roll", sub, r.driverRot.x) ||
            !c.WantFloat("a driver pitch", sub, r.driverRot.y) ||
            !c.WantFloat("a driver yaw", sub, r.driverRot.z) ||
            !c.WantFloat("a helper roll", sub, r.helperRot.x) ||
            !c.WantFloat("a helper pitch", sub, r.helperRot.y) ||
            !c.WantFloat("a helper yaw", sub, r.helperRot.z) ||
            !c.WantFloat("a helper X offset", sub, r.pos.x) ||
            !c.WantFloat("a helper Y offset", sub, r.pos.y) ||
            !c.WantFloat("a helper Z offset", sub, r.pos.z))
            return false;
        raw.push_back(std::move(r));
    }

    if (raw.empty())
        return c.Fail(cmd.line, "$driverbone \"" + pb.helpername + "\": no triggers");

    const bool sampled = std::any_of(raw.begin(), raw.end(),
                                     [](const Raw& r) { return r.frame >= 0; });
    if (sampled) {
        if (poseFile.empty())
            return c.Fail(cmd.line, "$driverbone \"" + pb.helpername +
                                    "\": posetrigger needs a `poseanim <file>` on the command");
        source::Source* ps = LoadSource(c, WithSourceExtension(c, poseFile), poseLine, false,
                                        nullptr, source::LoadKind::Animation);
        if (!ps)
            return false;
        // the named clip carries the frames; "BindPose" is the one-frame fallback
        source::SourceAnim* anim = nullptr;
        for (source::SourceAnim& sa : ps->anims)
            if (_stricmp(sa.name.c_str(), "BindPose") != 0) { anim = &sa; break; }
        if (!anim && !ps->anims.empty())
            anim = &ps->anims.front();
        if (!anim || anim->frames.empty())
            return c.Fail(poseLine, "$driverbone poseanim \"" + poseFile + "\": no animation frames");

        int driver = -1, helper = -1;
        for (size_t i = 0; i < ps->localBone.size(); ++i) {
            if (_stricmp(ps->localBone[i].name.c_str(), pb.drivername.c_str()) == 0)
                driver = static_cast<int>(i);
            if (_stricmp(ps->localBone[i].name.c_str(), pb.helpername.c_str()) == 0)
                helper = static_cast<int>(i);
        }
        if (driver < 0)
            return c.Fail(poseLine, "$driverbone poseanim \"" + poseFile +
                                    "\": no driver bone \"" + pb.drivername + "\"");
        if (helper < 0)
            return c.Fail(poseLine, "$driverbone poseanim \"" + poseFile +
                                    "\": no helper bone \"" + pb.helpername + "\"");

        // the loader pre-scales positions and AddTrigger scales again, so the
        // sampled offset goes back to authored units here
        const float unscale = c.in.scale != 0.0f ? 1.0f / c.in.scale : 1.0f;
        for (Raw& r : raw) {
            if (r.frame < 0)
                continue;
            if (r.frame >= static_cast<int>(anim->frames.size()))
                return c.Fail(r.at.line, "$driverbone posetrigger: \"" + poseFile + "\" has " +
                                         std::to_string(anim->frames.size()) + " frames");
            const auto& f = anim->frames[r.frame];
            if (static_cast<int>(f.size()) <= std::max(driver, helper))
                return c.Fail(r.at.line, "$driverbone posetrigger: frame " +
                                         std::to_string(r.frame) + " of \"" + poseFile +
                                         "\" does not pose every bone");
            const source::SrcBonePose& d = f[driver];
            const source::SrcBonePose& h = f[helper];
            r.driverRot = {RadToDeg(d.rot.x), RadToDeg(d.rot.y), RadToDeg(d.rot.z)};
            r.helperRot = {RadToDeg(h.rot.x), RadToDeg(h.rot.y), RadToDeg(h.rot.z)};
            r.pos = {h.pos.x * unscale, h.pos.y * unscale, h.pos.z * unscale};
        }
    }

    // emitted after the block so basepos applies wherever it was written. Added
    // before the scale, like the VRD's `(basepos + pos) * g_currentscale`.
    for (const Raw& r : raw) {
        const pm::Vector3 pos{basepos.x + r.pos.x, basepos.y + r.pos.y,
                              basepos.z + r.pos.z};
        // posetrigger samples a full parent-relative frame, so it is absolute
        // regardless of the block mode
        if (!AddTrigger(c, r.at.line, pb, r.tol, r.driverRot, r.helperRot, pos,
                        blockAbsolute || r.frame >= 0))
            return false;
    }
    return ApplyProceduralBone(c, cmd.line, std::move(pb));
}

// $driveraimat <bone> <target> <up x y z> <aim x y z>
//
// The engine rotates <bone> so its aim vector points at <target>, which is an
// attachment name if one matches and otherwise a bone name. The inline form of
// a VRD <aimconstraint>; the parent and the base position both come from the
// skeleton, so neither is asked for.
bool CmdDriverAimAt(QcReader& c, const Token& cmd) {
    cm::AimAtBone ab;
    ab.autobasepos = true;
    if (!c.Want("a bone name", cmd, ab.bonename) ||
        !c.Want("an aim target attachment or bone name", cmd, ab.aimname) ||
        !c.WantFloat("an up vector X", cmd, ab.upvector.x) ||
        !c.WantFloat("an up vector Y", cmd, ab.upvector.y) ||
        !c.WantFloat("an up vector Z", cmd, ab.upvector.z) ||
        !c.WantFloat("an aim vector X", cmd, ab.aimvector.x) ||
        !c.WantFloat("an aim vector Y", cmd, ab.aimvector.y) ||
        !c.WantFloat("an aim vector Z", cmd, ab.aimvector.z))
        return false;
    // unit length on read, like Grab_AimAtBones (a zero vector stays zero -
    // that is what VectorNormalize's epsilon divide is for)
    pm::VectorNormalize(ab.upvector);
    pm::VectorNormalize(ab.aimvector);

    return ApplyAimAtBone(c, cmd.line, std::move(ab));
}

// $proceduralbones "file.vrd" (Load_ProceduralBones -> Grab_QuatInterpBones).
// The legacy file form of $driverbone and $driveraimat. Unlike $driverbone the
// quatinterp poses here are ABSOLUTE (parent-relative), so the bind-pose fold
// is skipped downstream.
//
// Bone names here are non-strict (ProceduralBone::strictName): a name may drop
// the skeleton's dotted namespace, so "Bip01_R_Thigh" hits "ValveBiped.Bip01_R_Thigh".
//
//   <helper>   <bone> <parent> <controlparent> <control>
//   <basepos>  x y z          added to every LATER trigger position
//   <rotateaxis> / <jointorient>  x y z degrees, pre/post-rotate the pose
//   <trigger>  tol  trigX trigY trigZ  angX angY angZ  posX posY posZ
//   <display>  ignored - it is modelling-tool decoration
//
// An <aimconstraint> opens an aim-at block instead ($driveraimat's file form). Its
// <aimvector>/<upvector>/<basepos> lines belong to that block, so <basepos> means the aimat's own
// base position there and the file-scoped one everywhere else - stock studiomdl gets the same split
// by handing the file to Grab_AimAtBones until it hits a line it does not recognize.
//
//   <aimconstraint> <bone> <parent> <aimname>
//   <aimvector> / <upvector>  x y z    (normalized on read)
//   <basepos>   x y z
bool CmdProceduralBones(QcReader& c, const Token& cmd) {
    std::string filename;
    if (!c.Want("a .vrd file name", cmd, filename))
        return false;
    // the non-.vrd branch of Load_ProceduralBones reads axis-interp bones, a
    // different procedural type with no backend here
    if (_stricmp(pulse::FilePath(filename).extension().string().c_str(), ".vrd") != 0)
        return c.Fail(cmd.line, "$proceduralbones expects a .vrd file, got \"" +
                                filename + "\"");

    std::vector<fs::path> tried;
    const fs::path full = FindSourceFile(c, filename, &tried);
    if (full.empty())
        return FailMissing(c, cmd.line, "cannot find \"" + filename + "\"", tried);
    pulse::dependencies::Note(full.string());
    std::ifstream f(full.string(), std::ios::binary);
    if (!f)
        return c.Fail(cmd.line, "cannot open \"" + full.string() + "\"");

    cm::ProceduralBone* cur = nullptr;
    // set only INSIDE an <aimconstraint> block - see the header comment
    size_t curAim = static_cast<size_t>(-1);
    const size_t aimsBefore = c.in.aimatbones.size();
    // file-scoped, exactly like Grab_QuatInterpBones' locals: they persist
    // across <helper> lines and apply to every trigger that follows
    pm::Vector3 basepos{};
    pm::Vector3 rotateaxisDeg{}, jointorientDeg{};

    std::string line;
    int lineno = 0;
    while (std::getline(f, line)) {
        lineno++;
        // a VRD line is whitespace-delimited; names may be quoted (ScanVrdLine)
        std::vector<std::string> tok;
        for (size_t i = 0; i < line.size();) {
            if (std::isspace(static_cast<unsigned char>(line[i]))) { i++; continue; }
            std::string s;
            if (line[i] == '"') {
                for (i++; i < line.size() && line[i] != '"'; i++) s += line[i];
                if (i < line.size()) i++;
            } else {
                for (; i < line.size() && !std::isspace(static_cast<unsigned char>(line[i])); i++)
                    s += line[i];
            }
            tok.push_back(std::move(s));
        }
        if (tok.empty() || tok[0].empty())
            continue;
        // comments are not part of the format, but the fixtures carry them
        if (tok[0].compare(0, 2, "//") == 0)
            continue;

        const Token at{"$proceduralbones \"" + filename + "\" line " +
                       std::to_string(lineno), cmd.line, false};
        const std::string kw = Lower(tok[0]);
        auto num = [&](size_t i, float& out) {
            try {
                size_t used = 0;
                out = std::stof(tok[i], &used);
                return used == tok[i].size();
            } catch (const std::exception&) { return false; }
        };
        auto vec = [&](size_t i, pm::Vector3& out) {
            return num(i, out.x) && num(i + 1, out.y) && num(i + 2, out.z);
        };

        // only the three aim-at value lines stay inside an <aimconstraint>
        // block; anything else ends it (Grab_AimAtBones returns)
        if (kw != "<aimvector>" && kw != "<upvector>" && kw != "<basepos>")
            curAim = static_cast<size_t>(-1);

        if (kw == "<helper>") {
            if (tok.size() < 5)
                return c.Fail(cmd.line, at.text + ": <helper> expects "
                                        "<bone> <parent> <controlparent> <control>");
            c.in.proceduralbones.push_back(cm::ProceduralBone{});
            cur = &c.in.proceduralbones.back();
            cur->helpername = tok[1];
            cur->helperparentname = tok[2];
            cur->driverparentname = tok[3];
            cur->drivername = tok[4];
            cur->strictName = false;
        } else if (kw == "<aimconstraint>") {
            if (tok.size() < 4)
                return c.Fail(cmd.line, at.text + ": <aimconstraint> expects "
                                        "<bone> <parent> <aimname>");
            cm::AimAtBone ab;
            ab.bonename = tok[1];
            ab.parentname = tok[2];
            ab.aimname = tok[3];
            ab.strictName = false;
            c.in.aimatbones.push_back(std::move(ab));
            if (c.in.aimatbones.size() > static_cast<size_t>(pulse::limits::kMaxProceduralBones))
                return c.Fail(cmd.line, at.text + ": too many procedural bones");
            curAim = c.in.aimatbones.size() - 1;
        } else if (kw == "<aimvector>" || kw == "<upvector>") {
            if (curAim == static_cast<size_t>(-1))
                return c.Fail(cmd.line, at.text + ": " + tok[0] +
                                        " outside an <aimconstraint> block");
            pm::Vector3 v;
            if (tok.size() < 4 || !vec(1, v))
                return c.Fail(cmd.line, at.text + ": " + tok[0] + " expects x y z");
            pm::VectorNormalize(v);
            if (kw == "<aimvector>")
                c.in.aimatbones[curAim].aimvector = v;
            else
                c.in.aimatbones[curAim].upvector = v;
        } else if (kw == "<basepos>") {
            pm::Vector3 v;
            if (tok.size() < 4 || !vec(1, v))
                return c.Fail(cmd.line, at.text + ": <basepos> expects x y z");
            // inside an aim-at block this is that bone's own base position, not
            // the quatinterp trigger offset
            if (curAim != static_cast<size_t>(-1))
                c.in.aimatbones[curAim].basepos = v;
            else
                basepos = v;
        } else if (kw == "<rotateaxis>") {
            if (tok.size() < 4 || !vec(1, rotateaxisDeg))
                return c.Fail(cmd.line, at.text + ": <rotateaxis> expects x y z");
        } else if (kw == "<jointorient>") {
            if (tok.size() < 4 || !vec(1, jointorientDeg))
                return c.Fail(cmd.line, at.text + ": <jointorient> expects x y z");
        } else if (kw == "<display>") {
            // size + distance, modelling-tool decoration - nothing reads it
        } else if (kw == "<trigger>") {
            if (!cur)
                return c.Fail(cmd.line, at.text + ": <trigger> before any <helper>");
            float tol = 0.0f;
            pm::Vector3 driverRot, helperRot, pos;
            if (tok.size() < 11 || !num(1, tol) || !vec(2, driverRot) ||
                !vec(5, helperRot) || !vec(8, pos))
                return c.Fail(cmd.line, at.text + ": <trigger> expects tolerance + "
                                        "9 floats");
            // basepos is added before the scale, like stock studiomdl's `(basepos + pos) *
            // g_currentscale`
            pos = {basepos.x + pos.x, basepos.y + pos.y, basepos.z + pos.z};
            if (!AddTrigger(c, at.line, *cur, tol, driverRot, helperRot, pos, true))
                return false;
            if (cur->droppedTriggers) continue;

            // rotateaxis pre-rotates the helper pose, jointorient post-rotates it
            pm::Quaternion& q = cur->triggers.back().quat;
            if (rotateaxisDeg.x != 0.0f || rotateaxisDeg.y != 0.0f || rotateaxisDeg.z != 0.0f) {
                pm::Quaternion q1, q2;
                pm::AngleQuaternion({DegToRad(rotateaxisDeg.x), DegToRad(rotateaxisDeg.y),
                                     DegToRad(rotateaxisDeg.z)}, q1);
                pm::QuaternionMult(q1, q, q2);
                q = q2;
            }
            if (jointorientDeg.x != 0.0f || jointorientDeg.y != 0.0f || jointorientDeg.z != 0.0f) {
                pm::Quaternion q1, q2;
                pm::AngleQuaternion({DegToRad(jointorientDeg.x), DegToRad(jointorientDeg.y),
                                     DegToRad(jointorientDeg.z)}, q1);
                pm::QuaternionMult(q, q1, q2);
                q = q2;
            }
        } else {
            return c.Fail(cmd.line, at.text + ": unknown \"" + tok[0] + "\"");
        }
    }

    if (!cur && c.in.aimatbones.size() == aimsBefore)
        return c.Fail(cmd.line, "\"" + filename + "\" has no <helper> or "
                                "<aimconstraint>");
    return true;
}

// ---------------------------------------------------------------------------
// Hitboxes - $hboxset may use a body or select a set for following top-level
// $hbox commands. A bare $hbox falls into an implicit "default" set.
// ---------------------------------------------------------------------------

// One $hbox inside a $hboxset body:
//   $hbox <group> <bone> <minx> <miny> <minz> <maxx> <maxy> <maxz>
//         [angles <p> <y> <r>] [radius <r>] [name <hitboxname>]
// The trailing clauses are stock's positional optionals ($hbox ... [angles]
// [radius] [name]) turned into named ones, same treatment as $attachment.
static bool ParseHbox(QcReader& c, const Token& cmd, cm::HitboxSet& set) {
    cm::HitBox hb;
    if (!c.WantInt("a hit group", cmd, hb.group) ||
        !c.Want("a bone name", cmd, hb.bonename) ||
        !c.WantFloat("a min X", cmd, hb.bmin.x) ||
        !c.WantFloat("a min Y", cmd, hb.bmin.y) ||
        !c.WantFloat("a min Z", cmd, hb.bmin.z) ||
        !c.WantFloat("a max X", cmd, hb.bmax.x) ||
        !c.WantFloat("a max Y", cmd, hb.bmax.y) ||
        !c.WantFloat("a max Z", cmd, hb.bmax.z))
        return false;

    auto numeric = [](const Token& t) {
        if (t.quoted || t.text.empty()) return false;
        const char ch = t.text[0];
        return (ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.';
    };
    if (!c.AtCommand() && numeric(c.Cur())) {
        if (!c.WantFloat("a pitch", cmd, hb.angOffset.x) ||
            !c.WantFloat("a yaw", cmd, hb.angOffset.y) ||
            !c.WantFloat("a roll", cmd, hb.angOffset.z))
            return false;
        if (!c.AtCommand() && numeric(c.Cur()) &&
            !c.WantFloat("a capsule radius", cmd, hb.capsuleRadius))
            return false;
        if (!c.AtCommand() && !(!c.Cur().quoted && c.Cur().text == "}"))
            hb.name = c.toks[c.pos++].text;
    } else if (!c.AtCommand() && c.Cur().quoted) {
        hb.name = c.toks[c.pos++].text;
    }

    // a clause list ends at '}' or the next $hbox
    while (!c.AtCommand() && !(!c.Cur().quoted && c.Cur().text == "}")) {
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const std::string o = Lower(t.text);
        const Token sub{cmd.text + " " + t.text, t.line, false};

        if (!t.quoted && IsAnglesWord(o)) {
            if (!c.WantFloat("a pitch", sub, hb.angOffset.x) ||
                !c.WantFloat("a yaw", sub, hb.angOffset.y) ||
                !c.WantFloat("a roll", sub, hb.angOffset.z))
                return false;
        } else if (!t.quoted && o == "radius") {
            if (!c.WantFloat("a capsule radius", sub, hb.capsuleRadius))
                return false;
        } else if (!t.quoted && o == "name") {
            if (!c.Want("a hitbox name", sub, hb.name))
                return false;
        } else {
            return c.Fail(t.line, "$hbox: expected angles, radius or name, got \"" +
                                  t.text + "\"");
        }
    }

    return ApplyHbox(c, cmd.line, set, std::move(hb));
}

// $hboxset <name> [{ $hbox ... }] also accepts stock's flat, order-dependent
// form. Declaring any set turns automatic hitbox generation off entirely.
bool CmdHitboxSet(QcReader& c, const Token& cmd) {
    cm::HitboxSet set;
    if (!c.Want("a set name", cmd, set.name))
        return false;

    if (!c.AtCommand()) {
        if (c.Cur().quoted || c.Cur().text != "{")
            return c.Fail(c.Cur().line, cmd.text + " \"" + set.name +
                                        "\": expected '{' or the next $command");
        c.pos++;
        while (true) {
            if (c.Eof())
                return c.Fail(cmd.line, cmd.text + " \"" + set.name + "\": missing '}'");
            const Token t = c.toks[c.pos++];
            if (!t.quoted && t.text == "}")
                break;
            if (t.quoted || _stricmp(t.text.c_str(), "$hbox") != 0)
                return c.Fail(t.line, cmd.text + " \"" + set.name +
                                      "\": expected $hbox or '}', got \"" + t.text + "\"");
            if (!ParseHbox(c, t, set))
                return false;
        }
    }

    return ApplyHitboxSet(c, cmd.line, std::move(set));
}

bool CmdHboxOutsideSet(QcReader& c, const Token& cmd) {
    if (c.activeHitboxSet < 0) {
        pulse::diag::WarnAt({c.Path(), cmd.line}, "$hbox has no preceding $hboxset; using set \"default\"");
        c.in.hitboxsets.push_back({"default", {}});
        if (c.in.hitboxsets.size() > static_cast<size_t>(pulse::limits::kMaxHitboxSets))
            return c.Fail(cmd.line, "too many hitbox sets");
        c.activeHitboxSet = static_cast<int>(c.in.hitboxsets.size() - 1);
    }
    return ParseHbox(c, cmd, c.in.hitboxsets[static_cast<size_t>(c.activeHitboxSet)]);
}

bool CmdHGroup(QcReader& c, const Token& cmd) {
    int group;
    std::string bone;
    if (!c.WantInt("a hit group", cmd, group) ||
        !c.Want("a bone name", cmd, bone))
        return false;
    c.in.hitgroups.emplace_back(std::move(bone), group);
    return true;
}

// $renamehboxset <target> <newname> - rename an already-declared set.
//
// Acts on the sets declared ABOVE it, so it must be written after the
// $hboxset it renames; naming a set that does not exist yet is an error
// rather than a silently-deferred rename. The point is reusing one hitbox
// layout under a different set name - a shared block pulled in by (future)
// $include can be renamed at the use site without editing the block.
bool CmdRenameHboxSet(QcReader& c, const Token& cmd) {
    std::string target, newname;
    if (!c.Want("a hitbox set name", cmd, target) ||
        !c.Want("a new name", cmd, newname))
        return false;
    if (newname.empty())
        return c.Fail(cmd.line, "$renamehboxset: the new name cannot be empty");

    for (cm::HitboxSet& s : c.in.hitboxsets) {
        if (_stricmp(s.name.c_str(), target.c_str()) == 0) {
            s.name = std::move(newname);
            return true;
        }
    }
    return c.Fail(cmd.line, "$renamehboxset: no hitbox set named \"" + target +
                            "\" has been declared yet");
}

} // namespace pulse::loader::detail
