// applyanim.cpp - animations, sequences, weight lists and pose parameters (scriptapply.h).

#include "script/scriptapply.h"

#include <string>
#include <utility>
#include <vector>

#include "script/studioflags.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// A finished $animation: registered by name so a $sequence can name it.
bool ApplyAnimation(ScriptState& c, int line, cm::CompileInput::InAnim anim) {
    if (c.namedAnims.count(anim.name))
        return c.Fail(line, "duplicate animation name \"" + anim.name + "\"");

    c.namedAnims[anim.name] = static_cast<int>(c.in.anims.size());
    c.in.anims.push_back(std::move(anim));
    return true;
}

// An implied animation, written into the list but never named; returns its index.
int AddImpliedAnimation(ScriptState& c, cm::CompileInput::InAnim anim) {
    c.in.anims.push_back(std::move(anim));
    return static_cast<int>(c.in.anims.size()) - 1;
}

// $declaresequence <name>: empty override slot.
void ApplyDeclareSequence(ScriptState& c, std::string name) {
    cm::CompileInput::InSequence seq;
    seq.fadeintime = c.defaultFadeIn;
    seq.fadeouttime = c.defaultFadeOut;
    seq.name = std::move(name);
    seq.isDeclare = true;
    seq.flags |= kStudioOverride;
    c.in.sequences.push_back(std::move(seq));
}

// $includemodel "path/name.mdl": borrow an already-compiled model's sequences. Stored
// "models/"-prefixed and nothing is read at compile time - the engine links it on load. Suppresses
// the automatic "reference" bind-pose sequence a script with no $sequence would otherwise get.
bool ApplyIncludeModel(ScriptState& c, int line, const std::string& command, const std::string& name) {
    // must name a .mdl - a source .dmx/.smd or a bare name would compile fine
    // and leave a reference the engine silently fails to resolve
    if (name.size() < 4 || _stricmp(name.c_str() + name.size() - 4, ".mdl") != 0)
        return c.Fail(line, command + ": \"" + name + "\" must end in .mdl");
    if (c.in.includeModels.size() >= static_cast<size_t>(lim::kMaxIncludeModels))
        return c.Fail(line, command + ": too many entries (max " +
                            std::to_string(lim::kMaxIncludeModels) + ")");
    c.in.includeModels.push_back("models/" + name);
    return true;
}

// A finished $sequence. `blends` are indexes into the animation list, the first receiving the options. With
// `inherit` the implied blend anims after the first take anim 0's settings, as stock CopyAnimationSettings does:
// its fps, transform and whole ordered command list. Named animation references keep their own settings.
bool ApplySequence(ScriptState& c, int line, cm::CompileInput::InSequence seq, std::vector<int> blends, bool inherit) {
    for (const auto& s : c.in.sequences)
        if (_stricmp(s.name.c_str(), seq.name.c_str()) == 0)
            return c.Fail(line, "duplicate sequence name \"" + seq.name + "\"");
    if (blends.empty())
        return c.Fail(line, "sequence \"" + seq.name + "\" has no animations");

    for (size_t i = 1; inherit && i < blends.size(); i++) {
        cm::CompileInput::InAnim& dst = c.in.anims[blends[i]];
        if (dst.name.empty() || dst.name[0] != '@')
            continue;
        const cm::CompileInput::InAnim& src0 = c.in.anims[blends[0]];
        dst.fps = src0.fps;
        dst.adjust = src0.adjust;
        dst.adjustSet = src0.adjustSet;
        dst.scale = src0.scale;
        dst.rotation = src0.rotation;
        dst.rotationSet = src0.rotationSet;
        dst.motiontype = src0.motiontype;
        dst.cmds.insert(dst.cmds.end(), src0.cmds.begin(), src0.cmds.end());
        dst.ikrules.insert(dst.ikrules.end(), src0.ikrules.begin(), src0.ikrules.end());
    }

    seq.animIndex = blends[0];
    if (blends.size() > 1)
        seq.blendAnims = std::move(blends);
    c.in.sequences.push_back(std::move(seq));
    return true;
}

// The semantic half of $weightlist: one list per name, and the named lists share
// kMaxWeightlists - 1 because slot 0 is the default list.
bool ApplyWeightList(ScriptState& c, int line, cm::WeightList list) {
    for (const auto& e : c.in.weightlists)
        if (_stricmp(e.name.c_str(), list.name.c_str()) == 0)
            return c.Fail(line, "duplicate weightlist \"" + list.name + "\"");
    c.in.weightlists.push_back(std::move(list));
    if (c.in.weightlists.size() > static_cast<size_t>(pulse::limits::kMaxWeightlists) - 1)
        return c.Fail(line, "too many weightlists");
    return true;
}

// A fully stated $poseparameter; a name declared before is updated in place, as LookupPoseParameter does.
bool ApplyPoseParameter(ScriptState& c, int line, const cm::PoseParam& param) {
    cm::PoseParam* pp = nullptr;
    for (auto& e : c.in.poseparams)
        if (_stricmp(e.name.c_str(), param.name.c_str()) == 0) { pp = &e; break; }
    if (!pp) {
        c.in.poseparams.push_back(param);
    } else {
        pp->min = param.min;
        pp->max = param.max;
        pp->flags = param.flags;
        pp->loop = param.loop;
    }
    if (c.in.poseparams.size() > static_cast<size_t>(pulse::limits::kMaxPoseParam))
        return c.Fail(line, "too many pose parameters");
    return true;
}

} // namespace pulse::loader::detail
