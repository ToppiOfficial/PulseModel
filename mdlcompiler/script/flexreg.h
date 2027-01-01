// flexreg.h - PulseMDL
//
// Flex / morph registration, shared by both front ends. The global flexdesc /
// flexcontroller / flexrule / flexkey tables are built here from two inputs:
//
//   1. every body's source contributes its delta states (morphs -> flexkeys),
//      plus the imported flex rig - a render mesh carries morphs only, and the
//      rig behind them comes from the `.qc`'s $datamodelflexes;
//   2. the script-authored ManualFlex block from $flexcontroller /
//      $flexlocalvar / $flexrule / $flexcorrective.
//
// Registration ORDER defines the table indices and the string table, so both
// front ends must go through RegisterFlex() to stay byte-identical.

#ifndef PULSEMDL_FLEXREG_H
#define PULSEMDL_FLEXREG_H

#include <cctype>
#include <functional>
#include <string>
#include <vector>

#include "compile/compile.h"

namespace pulse::loader {

struct FaceMarkup;

// A byte of a name in rule text: a letter, a digit, _ or part of a non-ASCII UTF-8 character. A name does not
// start with a digit.
inline bool IsRuleNameByte(char c) {
    const auto byte = static_cast<unsigned char>(c);
    return byte >= 0x80 || std::isalnum(byte) || byte == '_';
}

// The script-authored flex block. Both front ends fill this and hand it to
// RegisterFlex(); nothing in here is format-specific.
struct ManualFlex {
    // one $flexcontroller name / MorphController element
    struct Controller {
        std::string name;
        std::string group = "default"; // the .mdl "type" (UI group)
        float min = 0.0f;
        float max = 1.0f;
    };

    // one morphrulelist entry. Exactly one form applies:
    //   localvar      - reserve a flexdesc, no rule ($flexlocalvar)
    //   !combo.empty  - corrective: FETCH each control, then COMBO n
    //   else          - infix expression, shunting-yarded to RPN ($flexrule)
    struct Rule {
        std::string name; // flexdesc the rule drives
        std::string expr;
        std::vector<std::string> combo; // bare = controller, %x = flexdesc
        bool localvar = false;
    };

    // $flexdominate / MorphDominationRule: appended to the target's rule after
    // every other rule exists, so the ops trail its COMBO
    struct Domination {
        std::string name;
        std::vector<std::string> dominators; // bare = controller, %x = flexdesc
    };

    // $morphsplitstereo: flag an encoded delta state stereo. `factor` != 0
    // synthesizes the per-vertex balance the mesh does not carry, off the base
    // vertex X - the primitive equivalent of a painted DMX balance map.
    struct StereoSplit {
        std::string name;
        float factor = 0.0f;
        bool quietOverride = false;
    };

    // $flex2way / $flexnway: one slider driving `morphs` through 2WAY / NWAY ops
    struct Remap {
        bool nway = false;
        std::string name;
        std::string group = "default";
        float min = 0.0f;
        float max = 1.0f;
        std::vector<std::string> morphs; // NWAY: slider order
    };

    std::vector<Controller> controllers;
    std::vector<Remap> remaps;
    std::vector<Rule> rules; // ORDER-SIGNIFICANT
    std::vector<StereoSplit> stereoSplits;
    std::vector<Domination> dominations;

    // $datamodelflexes, merged across every one in the script and already
    // filtered by its inline import list. Stamped onto every render mesh that
    // carries a matching morph before any registration runs, so from there on
    // the pass is the same as when a source carried its own rig.
    source::FlexRig datamodel;

    // A front end's own flex content, registered after the lists above once every body is in.
    std::function<bool(compile::CompileInput&, std::string*)> custom;
};

// Walk in.bodyparts and build the global flex tables on `in`. Only sources
// actually used by a body contribute - a render mesh that carries delta states
// but is never referenced registers nothing. Returns false + err on failure.
bool RegisterFlex(compile::CompileInput& in, const ManualFlex& manual, std::string* err,
                  const FaceMarkup* face = nullptr);

// find (stricmp) or append. Exposed for the face-markup pass, which registers eyelid/mouth descs of
// its own during registration. Returns the index, or -1 + err past kMaxFlexDesc.
int AddFlexdesc(compile::CompileInput& in, const std::string& name, std::string* err);

} // namespace pulse::loader

#endif // PULSEMDL_FLEXREG_H
