// qcflex.cpp - flex controllers and rules, eyes, mouths and eyelids.

#include "qc/qccommands.h"

#include <string>
#include <utility>

#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// $boneflexdriver <bone> <tx|ty|tz> <flexcontroller> <min> <max>: a bone's translation along one
// axis drives a flex controller. Both the bone and the controller are find-or-create, so repeating
// the command for the same bone adds another control rather than replacing it.
bool CmdBoneFlexDriver(QcReader& c, const Token& cmd) {
    std::string bone, component, controller;
    if (!c.Want("a bone name", cmd, bone) ||
        !c.Want("a bone component (tx/ty/tz)", cmd, component) ||
        !c.Want("a flex controller name", cmd, controller))
        return false;

    // stock matches on prefix, so "tx"/"ty"/"tz" and anything starting with them
    int nComponent = -1;
    static const char* kComponents[] = {"tx", "ty", "tz"};
    for (int i = 0; i < 3; i++)
        if (component.size() >= 2 && _strnicmp(component.c_str(), kComponents[i], 2) == 0) {
            nComponent = i;
            break;
        }
    if (nComponent == -1)
        return c.Fail(cmd.line, "$boneflexdriver: invalid bone component \"" +
                                component + "\", must be one of tx/ty/tz");

    cm::BoneFlexDriverControl ctrl;
    ctrl.controllername = controller;
    ctrl.component = nComponent;
    if (!c.WantFloat("a min value", cmd, ctrl.min) ||
        !c.WantFloat("a max value", cmd, ctrl.max))
        return false;

    cm::BoneFlexDriver* driver = nullptr;
    for (auto& d : c.in.boneflexdrivers)
        if (_stricmp(d.bonename.c_str(), bone.c_str()) == 0) { driver = &d; break; }
    if (!driver) {
        c.in.boneflexdrivers.emplace_back();
        driver = &c.in.boneflexdrivers.back();
        driver->bonename = bone;
    }
    // find-or-create on the control too: the same controller named twice for one
    // bone updates that control in place
    for (auto& existing : driver->controls)
        if (_stricmp(existing.controllername.c_str(), controller.c_str()) == 0) {
            existing = ctrl;
            return true;
        }
    driver->controls.push_back(std::move(ctrl));
    return true;
}

// ---------------------------------------------------------------------------
// Flex / morph commands are global. Only meshes used by bodygroups contribute.
// QcReader::manual is registered after parsing, in finished bodygroup order.
// ---------------------------------------------------------------------------

// $flexcontroller <group> [range <min> <max>] <name> [<name>...]. `range` applies to every name
// AFTER it, so one line can mix ranges. Redefining an existing controller warns and keeps the
// first.
bool CmdFlexController(QcReader& c, const Token& cmd) {
    std::string group;
    if (!c.Want("a controller group", cmd, group))
        return false;

    float rangeMin = 0.0f;
    float rangeMax = 1.0f;
    int names = 0;
    while (!c.AtCommand()) {
        const Token& t = *c.Next();
        if (!t.quoted && _stricmp(t.text.c_str(), "range") == 0) {
            c.MarkOption();
            if (!c.WantFloat("a range min", cmd, rangeMin) ||
                !c.WantFloat("a range max", cmd, rangeMax))
                return false;
            continue;
        }
        ManualFlex::Controller ctrl;
        ctrl.name = t.text;
        ctrl.group = group;
        ctrl.min = rangeMin;
        ctrl.max = rangeMax;
        c.manual.controllers.push_back(std::move(ctrl));
        names++;
    }
    if (names == 0)
        return c.Fail(cmd.line, "$flexcontroller expects at least one controller name after "
                                "the group \"" + group + "\"");
    return true;
}

// $flex2way <group> [range <min> <max>] <controller> <morphNeg> <morphPos>
// $flexnway <group> [range <min> <max>] <controller> <morph> <morph> <morph> [<morph>...]
// One slider driving existing morph targets: 2WAY splits it into a negative and a positive morph,
// NWAY sweeps a window across the morphs in order. Range defaults to -1..1 (2way) and 0..1 (nway).
static bool ParseFlexRemap(QcReader& c, const Token& cmd, bool nway) {
    ManualFlex::Remap remap;
    remap.nway = nway;
    remap.min = nway ? 0.0f : -1.0f;
    if (!c.Want("a controller group", cmd, remap.group))
        return false;

    if (!c.AtCommand() && !c.Cur().quoted && _stricmp(c.Cur().text.c_str(), "range") == 0) {
        c.Next();
        c.MarkOption();
        if (!c.WantFloat("a range min", cmd, remap.min) ||
            !c.WantFloat("a range max", cmd, remap.max))
            return false;
    }

    if (!c.Want("a controller name", cmd, remap.name))
        return false;
    while (!c.AtCommand())
        remap.morphs.push_back(c.Next()->text);

    const std::string where = cmd.text + " \"" + remap.name + "\"";
    if (nway && remap.morphs.size() < 3)
        return c.Fail(cmd.line, where + " expects at least three morphs (for two, use $flex2way)");
    if (!nway && remap.morphs.size() != 2)
        return c.Fail(cmd.line, where + " expects exactly two morphs: the negative, then the "
                                "positive");

    for (const ManualFlex::Remap& other : c.manual.remaps) {
        if (_stricmp(other.name.c_str(), remap.name.c_str()) == 0)
            return c.Fail(cmd.line, where + ": controller already defined by another remap");
    }
    for (size_t i = 0; i < remap.morphs.size(); ++i) {
        bool repeated = false;
        for (size_t j = 0; j < i && !repeated; ++j)
            repeated = _stricmp(remap.morphs[i].c_str(), remap.morphs[j].c_str()) == 0;
        for (const ManualFlex::Remap& other : c.manual.remaps)
            for (const std::string& m : other.morphs)
                repeated = repeated || _stricmp(m.c_str(), remap.morphs[i].c_str()) == 0;
        if (repeated)
            return c.Fail(cmd.line, where + ": morph \"" + remap.morphs[i] +
                                    "\" is already driven by a remap");
    }

    c.manual.remaps.push_back(std::move(remap));
    return true;
}

bool CmdFlex2Way(QcReader& c, const Token& cmd) { return ParseFlexRemap(c, cmd, false); }
bool CmdFlexNWay(QcReader& c, const Token& cmd) { return ParseFlexRemap(c, cmd, true); }

// $flexlocalvar <name> [<name>...]  (the `localvar` model option): reserves a
// flexdesc that drives no geometry, so $flexrule can share intermediate values.
bool CmdFlexLocalVar(QcReader& c, const Token& cmd) {
    int names = 0;
    while (!c.AtCommand()) {
        ManualFlex::Rule rule;
        rule.name = c.Next()->text;
        rule.localvar = true;
        c.manual.rules.push_back(std::move(rule));
        names++;
    }
    if (names == 0)
        return c.Fail(cmd.line, "$flexlocalvar expects at least one name");
    return true;
}

// $flexrule <result> = <expression> The expression runs to the next $command. It is re-joined into
// one string and handed to the shunting-yard parser, which does its own tokenizing - so "(1 - %x)"
// and "(1-%x)" parse the same however this file's lexer split them.
bool CmdFlexRule(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a morph name", cmd, name))
        return false;

    // Accept the studiomdl `%morph = rule` spelling; the '%' may lex separately.
    if (name == "%") {
        if (!c.Want("a morph name after '%'", cmd, name))
            return false;
    } else if (name.size() > 1 && name[0] == '%') {
        name.erase(0, 1);
    }

    std::string eq;
    if (!c.Want("'=' after the morph name", cmd, eq))
        return false;
    if (eq != "=")
        return c.Fail(cmd.line, "$flexrule expects '=' after \"" + name + "\", got \"" + eq +
                                "\" (write it as its own token: $flexrule " + name +
                                " = <expression>)");

    ManualFlex::Rule rule;
    rule.name = name;
    while (!c.AtCommand()) {
        if (!c.Cur().quoted && c.Cur().text == "\\\\") {
            ++c.pos;
            continue;
        }
        if (!rule.expr.empty())
            rule.expr += ' ';
        rule.expr += c.Next()->text;
    }
    if (rule.expr.empty())
        return c.Fail(cmd.line, "$flexrule \"" + name + "\" has no expression");

    c.manual.rules.push_back(std::move(rule));
    return true;
}

// ---------------------------------------------------------------------------
// Face markup is global. A shared list preserves command order: $eyelid names
// $eyeball indices, and $mouth/$eyelid append to the global flexdesc table.
// ---------------------------------------------------------------------------

// $eyeball <name> bone <b> origin <x y z> material <m> [diameter <d>] [angle <deg>] [pupilscale
// <s>] [center]. Named clauses, unlike QC's positional form. Binds to every body whose mesh uses
// `material`; matching no body at all is a hard error, same as stock. `center` puts the eyeball at
// the bbox center of the material's verts and makes `origin` an offset from it, in final
// (post-$translatemodel, post-90-Z) axes - so it is optional there.
bool CmdEyeball(QcReader& c, const Token& cmd) {
    FaceMarkup::Entry entry;
    entry.kind = FaceMarkup::Kind::Eyeball;
    if (!c.Want("an eyeball name", cmd, entry.eyeball.name))
        return false;

    bool haveBone = false, haveMaterial = false, haveOrigin = false;
    while (!c.AtCommand()) {
        const Token& t = *c.Next();
        c.MarkOption();
        const std::string o = Lower(t.text);
        if (o == "bone") {
            if (!c.Want("a bone name", cmd, entry.eyeball.bonename)) return false;
            haveBone = true;
        } else if (o == "material") {
            if (!c.Want("a material name", cmd, entry.eyeball.material)) return false;
            haveMaterial = true;
        } else if (IsOriginWord(o)) {
            if (!c.WantFloat("an origin x", cmd, entry.eyeball.origin.x) ||
                !c.WantFloat("an origin y", cmd, entry.eyeball.origin.y) ||
                !c.WantFloat("an origin z", cmd, entry.eyeball.origin.z))
                return false;
            haveOrigin = true;
        } else if (o == "diameter") {
            if (!c.WantFloat("a diameter", cmd, entry.eyeball.diameter)) return false;
        } else if (o == "angle") {
            if (!c.WantFloat("an angle in degrees", cmd, entry.eyeball.angle)) return false;
        } else if (o == "pupilscale") {
            if (!c.WantFloat("a pupil scale", cmd, entry.eyeball.pupilscale)) return false;
        } else if (o == "center") {
            entry.eyeball.center = true;
        } else {
            return c.Fail(t.line, "$eyeball: unknown option \"" + t.text +
                                  "\" (expected bone/origin/material/diameter/angle/"
                                  "pupilscale/center)");
        }
    }
    if (!haveBone)
        return c.Fail(cmd.line, "$eyeball \"" + entry.eyeball.name + "\": missing `bone`");
    if (!haveMaterial)
        return c.Fail(cmd.line, "$eyeball \"" + entry.eyeball.name + "\": missing `material`");
    if (!haveOrigin && !entry.eyeball.center)
        return c.Fail(cmd.line, "$eyeball \"" + entry.eyeball.name + "\": missing `origin`");

    c.face.entries.push_back(std::move(entry));
    return true;
}

// $mouth <controller> <bone> <forward x y z>. The index is implicit - declaration order. The
// controller registers a flexdesc and the bone is force-kept, because the mouth shader reads it.
bool CmdMouth(QcReader& c, const Token& cmd) {
    FaceMarkup::Entry entry;
    entry.kind = FaceMarkup::Kind::Mouth;
    if (!c.Want("a flex controller name", cmd, entry.mouth.controller) ||
        !c.Want("a bone name", cmd, entry.mouth.bonename) ||
        !c.WantFloat("a forward x", cmd, entry.mouth.forward.x) ||
        !c.WantFloat("a forward y", cmd, entry.mouth.forward.y) ||
        !c.WantFloat("a forward z", cmd, entry.mouth.forward.z))
        return false;
    c.face.entries.push_back(std::move(entry));
    return true;
}

// $eyelid <upper|lower> [flexdesc <name>] lowerer <delta> <target>
//         neutral <delta> <target> raiser <delta> <target> [split <distance>]
//         (righteyeball <name> lefteyeball <name> | eyeball <name>)
//
// `split` masks the deltas to one side of the midline, so a delta that moves
// both lids can serve one eye per line; the sign picks the side and the
// magnitude is the blend band. Omitted = the whole delta, which is what
// per-side authored DMX deltas want.
//
// Poses are addressed by delta name, not VTA frame index, and resolve against
// whichever body carries one; "-" means the pose has no vertex data. The
// righteyeball/lefteyeball form covers both eyes with one desc pair; `eyeball`
// with `flexdesc` is the per-eye form, one line per eye. Both need the $eyeball
// lines they name to come first.
bool CmdEyelid(QcReader& c, const Token& cmd) {
    FaceMarkup::Entry entry;
    entry.kind = FaceMarkup::Kind::Eyelid;

    std::string type;
    if (!c.Want("\"upper\" or \"lower\"", cmd, type))
        return false;
    if (_stricmp(type.c_str(), "upper") == 0) {
        entry.eyelid.upper = true;
    } else if (_stricmp(type.c_str(), "lower") == 0) {
        entry.eyelid.upper = false;
    } else {
        return c.Fail(cmd.line, "$eyelid: type must be \"upper\" or \"lower\", got \"" +
                                type + "\"");
    }

    static const char* kSuffix[3] = {"lowerer", "neutral", "raiser"};
    bool haveSlot[3] = {false, false, false};
    while (!c.AtCommand()) {
        const Token& t = *c.Next();
        c.MarkOption();
        const std::string o = Lower(t.text);
        int slot = -1;
        for (int i = 0; i < 3; ++i)
            if (o == kSuffix[i]) { slot = i; break; }
        if (slot >= 0) {
            if (!c.Want("a delta state name or \"-\"", cmd, entry.eyelid.delta[slot]) ||
                !c.WantFloat("a lid target", cmd, entry.eyelid.target[slot]))
                return false;
            if (entry.eyelid.delta[slot] == "-")
                entry.eyelid.delta[slot].clear();
            // targets are scaled at parse time (`* g_currentscale`)
            entry.eyelid.target[slot] *= c.in.scale;
            haveSlot[slot] = true;
        } else if (o == "split") {
            if (!c.WantFloat("a split distance", cmd, entry.eyelid.split)) return false;
        } else if (o == "flexdesc") {
            if (!c.Want("a flexdesc name", cmd, entry.eyelid.basedesc)) return false;
        } else if (o == "eyeball") {
            if (!c.Want("an eyeball name", cmd, entry.eyelid.eyeball)) return false;
        } else if (o == "righteyeball") {
            if (!c.Want("an eyeball name", cmd, entry.eyelid.righteyeball)) return false;
        } else if (o == "lefteyeball") {
            if (!c.Want("an eyeball name", cmd, entry.eyelid.lefteyeball)) return false;
        } else {
            return c.Fail(t.line, "$eyelid: unknown option \"" + t.text +
                                  "\" (expected lowerer/neutral/raiser/split/flexdesc/eyeball/"
                                  "righteyeball/lefteyeball)");
        }
    }
    for (int i = 0; i < 3; ++i)
        if (!haveSlot[i])
            return c.Fail(cmd.line, std::string("$eyelid ") + type + ": missing `" +
                                    kSuffix[i] + " <delta> <target>`");
    const bool mono = !entry.eyelid.eyeball.empty();
    if (mono) {
        if (!entry.eyelid.righteyeball.empty() || !entry.eyelid.lefteyeball.empty())
            return c.Fail(cmd.line, "$eyelid " + type +
                                    ": `eyeball` is the per-eye form, it cannot be mixed with "
                                    "`righteyeball`/`lefteyeball`");
        if (entry.eyelid.basedesc.empty())
            return c.Fail(cmd.line, "$eyelid " + type +
                                    ": the `eyeball` form needs `flexdesc <name>` for its lid "
                                    "flexdesc");
    } else {
        if (!entry.eyelid.basedesc.empty())
            return c.Fail(cmd.line, "$eyelid " + type +
                                    ": `flexdesc` only applies to the `eyeball` form; the "
                                    "paired form names its descs after the type");
        if (entry.eyelid.righteyeball.empty())
            return c.Fail(cmd.line, "$eyelid " + type + ": missing `righteyeball <name>`");
        if (entry.eyelid.lefteyeball.empty())
            return c.Fail(cmd.line, "$eyelid " + type + ": missing `lefteyeball <name>`");
    }

    c.face.entries.push_back(std::move(entry));
    return true;
}

// $flexcorrective <morph> <control> <control> [<control>...]
// The hand-authored form of a DMX combination operator's corrective: the morph
// fires only when every listed control is up. Bare name = a flex controller,
// %name = another morph. Compiles to one fetch per control, then COMBO n - the
// same op shape AddBodyFlexRuleForKey builds.
bool CmdFlexCorrective(QcReader& c, const Token& cmd) {
    ManualFlex::Rule rule;
    if (!c.Want("a morph name", cmd, rule.name))
        return false;

    while (!c.AtCommand())
        rule.combo.push_back(c.Next()->text);

    if (rule.combo.size() < 2)
        return c.Fail(cmd.line, "$flexcorrective \"" + rule.name + "\" expects at least two "
                                "controls to combine (for one, use $flexrule " + rule.name +
                                " = <control>)");

    c.manual.rules.push_back(std::move(rule));
    return true;
}

// $flexdominate <morph> <dominator> [<dominator>...]
// The hand-authored form of a DMX domination rule: the listed controls suppress
// the morph as they rise. Bare name = a flex controller, %name = another morph.
// Appended to the morph's rule after every rule exists (ApplyDominations), so it
// needs the morph to already have one - a $flexcorrective or $flexrule.
bool CmdFlexDominate(QcReader& c, const Token& cmd) {
    ManualFlex::Domination dom;
    if (!c.Want("a morph name", cmd, dom.name))
        return false;

    while (!c.AtCommand())
        dom.dominators.push_back(c.Next()->text);

    if (dom.dominators.empty())
        return c.Fail(cmd.line, "$flexdominate \"" + dom.name + "\" expects at least one "
                                "dominating control");

    c.manual.dominations.push_back(std::move(dom));
    return true;
}

// $morphsplitstereo [splitfactor <f>] <morph> [<morph>...]
// Split an already-encoded delta state into its <name>L/<name>R desc pair, the
// same split a stereo combination control would have made. There is no
// controller side to this: the engine blends the pair off the mesh's per-vertex
// balance. `splitfactor` synthesizes that balance from the base vertex X for a
// mesh that carries none (a primitive midline threshold, not a painted DMX
// weight); without it the mesh must have real balance data or nothing drives the
// halves apart (WarnStereoWithoutBalance). Like $flexcontroller's `range` it
// applies to every name AFTER it, so one line can mix factors. 0 is the default
// and means "no synthesis" - pass it explicitly to go back to the mesh's own
// balance for the names that follow.
bool CmdMorphSplitStereo(QcReader& c, const Token& cmd) {
    float factor = 0.0f;
    int names = 0;
    while (!c.AtCommand()) {
        const Token& t = *c.Next();
        if (!t.quoted && _stricmp(t.text.c_str(), "splitfactor") == 0) {
            c.MarkOption();
            if (!c.WantFloat("a split factor", cmd, factor))
                return false;
            continue;
        }
        c.manual.stereoSplits.push_back({t.text, factor});
        names++;
    }
    if (names == 0)
        return c.Fail(cmd.line, "$morphsplitstereo expects at least one morph name");
    return true;
}

// $renamemorph <morph> <newname> - rename a source delta state. Held until the
// script is parsed (ApplyMorphRenames), so it may sit anywhere: every morph
// reference in the script is rewritten with it, before or after.
bool CmdRenameMorph(QcReader& c, const Token& cmd) {
    QcReader::MorphRename rn;
    rn.line = cmd.line;
    if (!c.Want("a morph name", cmd, rn.from) || !c.Want("a new morph name", cmd, rn.to))
        return false;
    if (_stricmp(rn.from.c_str(), rn.to.c_str()) != 0)
        c.morphRenames.push_back(std::move(rn));
    return true;
}

// $flexcullmethod <name> - how hard the flex tables are pruned once everything
// is registered. Replaces studiomdl's -cullmorphs and -cullflex launch options,
// which are both folded into "aggressive". See CullFlex() in compile.cpp.
bool CmdFlexCullMethod(QcReader& c, const Token& cmd) {
    std::string m;
    if (!c.WantOption("a cull method name", cmd, m))
        return false;
    if (_stricmp(m.c_str(), "aggressive") == 0)
        c.in.flexCullMethod = cm::FlexCullMethod::Aggressive;
    else if (_stricmp(m.c_str(), "rules_only") == 0)
        c.in.flexCullMethod = cm::FlexCullMethod::RulesOnly;
    else if (_stricmp(m.c_str(), "duplicates") == 0)
        c.in.flexCullMethod = cm::FlexCullMethod::Duplicates;
    else if (_stricmp(m.c_str(), "none") == 0)
        c.in.flexCullMethod = cm::FlexCullMethod::None;
    else
        return c.Fail(cmd.line, "unknown $flexcullmethod \"" + m +
                                "\" (expected aggressive/rules_only/duplicates/none)");
    return true;
}

} // namespace pulse::loader::detail
