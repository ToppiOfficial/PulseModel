// finish.cpp - the passes that need the whole script read (scriptapply.h FinishScript).

#include "script/scriptapply.h"

#include <algorithm>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "script/flexreg.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// Rewrite %name -> %newname in a flex rule expression. A bare name there is a
// controller, never a morph.
static std::string RenameExprMorph(const std::string& expr, const std::string& from,
                            const std::string& to) {
    std::string out;
    for (size_t i = 0; i < expr.size();) {
        if (expr[i] != '%') {
            out.push_back(expr[i++]);
            continue;
        }
        size_t j = i + 1;
        while (j < expr.size() && static_cast<unsigned char>(expr[j]) <= 32)
            ++j; // the rule lexer allows "% name"
        const size_t start = j;
        while (j < expr.size() && pulse::loader::IsRuleNameByte(expr[j]))
            ++j;
        const std::string name = expr.substr(start, j - start);
        out += '%' + (_stricmp(name.c_str(), from.c_str()) == 0 ? to : name);
        i = j;
    }
    return out;
}

// $renamemorph: the delta states plus every script reference to them, in one
// pass after parsing. Renames apply in script order, so chains work.
static bool ApplyMorphRenames(ScriptState& c) {
    for (const ScriptState::MorphRename& rn : c.morphRenames) {
        auto swapName = [&](std::string& s) {
            if (_stricmp(s.c_str(), rn.from.c_str()) == 0)
                s = rn.to;
        };
        // operand form: %name is a morph, a bare name is a controller
        auto swapOperand = [&](std::string& s) {
            if (!s.empty() && s[0] == '%' && _stricmp(s.c_str() + 1, rn.from.c_str()) == 0)
                s = '%' + rn.to;
        };

        // The rename is global, so the target must be free everywhere - merging
        // into a name another mesh already uses is never what was meant.
        for (const auto& src : c.in.sources)
            for (const source::SrcMorphAnim& m : src->morphs)
                if (_stricmp(m.name.c_str(), rn.to.c_str()) == 0)
                    return c.Fail(rn.line, "$renamemorph \"" + rn.from + "\" -> \"" + rn.to +
                                               "\": " + src->filename +
                                               " already has a morph \"" + rn.to + "\"");

        bool hit = false;
        for (auto& src : c.in.sources) {
            for (source::SrcMorphAnim& m : src->morphs)
                if (_stricmp(m.name.c_str(), rn.from.c_str()) == 0) {
                    m.name = rn.to;
                    hit = true;
                }
            for (source::SrcFlexKey& k : src->flexkeys)
                if (_stricmp(k.name.c_str(), rn.from.c_str()) == 0) {
                    k.name = rn.to;
                    hit = true;
                }
            for (source::SrcFlexRule& r : src->dmeFlexRules) {
                swapName(r.name);
                r.expr = RenameExprMorph(r.expr, rn.from, rn.to);
            }
        }
        if (!hit)
            return c.Fail(rn.line, "$renamemorph names \"" + rn.from +
                                       "\", which is not a morph in any $rendermesh");

        for (ManualFlex::Rule& r : c.manual.rules) {
            swapName(r.name);
            for (std::string& op : r.combo)
                swapOperand(op);
            r.expr = RenameExprMorph(r.expr, rn.from, rn.to);
        }
        for (ManualFlex::Domination& d : c.manual.dominations) {
            swapName(d.name);
            for (std::string& op : d.dominators)
                swapOperand(op);
        }
        for (ManualFlex::StereoSplit& s : c.manual.stereoSplits)
            swapName(s.name);
        for (ManualFlex::Remap& remap : c.manual.remaps)
            for (std::string& morph : remap.morphs)
                swapName(morph);
        for (source::FlexRig::Corrective& cor : c.manual.datamodel.correctives)
            swapName(cor.delta);
        for (source::SrcFlexRule& r : c.manual.datamodel.rules) {
            swapName(r.name);
            r.expr = RenameExprMorph(r.expr, rn.from, rn.to);
        }
        for (cm::CompileInput::FixedFlex& fx : c.in.fixedFlexes)
            swapName(fx.name);
        for (ScriptState::PendingAttachment& a : c.attachments)
            for (std::string& m : a.flexmorphs)
                swapName(m);
        for (FaceMarkup::Entry& e : c.face.entries)
            if (e.kind == FaceMarkup::Kind::Eyelid)
                for (std::string& d : e.eyelid.delta)
                    swapName(d);
        for (source::WrinkleScaleOption& w : c.wrinkleScales)
            swapName(w.shape);
    }
    return true;
}

// Build the attachment matrices once the script is fully read. Clause order in
// the matrix mirrors the .pulsemdl loader exactly: absolute seeds local from
// the inverse model rotation, an explicit angles overrides the rotation part,
// and the translation is stuffed in last.
static void FinishAttachments(ScriptState& c) {
    std::vector<cm::Attachment> scripted;
    const pm::RadianEuler defaultRot =
        c.in.rotationSet
            ? c.in.rotation
            : (c.in.upAxisY ? pm::RadianEuler{pm::kPiF / 2.0f, 0.0f, pm::kPiF / 2.0f}
                            : pm::RadianEuler{0.0f, 0.0f, pm::kPiF / 2.0f});

    for (const ScriptState::PendingAttachment& p : c.attachments) {
        // a $declareattachment nothing scripted claimed: adopt the DMX source
        // attachment of that name, lifting it out of the floating tail so it
        // lands at the pinned index instead of after every scripted one
        if (!p.filled) {
            auto it = std::find_if(c.in.attachments.begin(), c.in.attachments.end(),
                                   [&p](const cm::Attachment& a) {
                                       return _stricmp(a.name.c_str(), p.name.c_str()) == 0;
                                   });
            if (it == c.in.attachments.end()) {
                std::fprintf(stderr,
                             "warning: $declareattachment \"%s\": never defined, dropping\n",
                             p.name.c_str());
                continue;
            }
            scripted.push_back(std::move(*it));
            c.in.attachments.erase(it);
            continue;
        }

        cm::Attachment att;
        att.name = p.name;
        att.bonename = p.bone;
        att.type = p.type;
        att.flags = p.flags;
        att.flexgroups = p.flexgroups;
        att.flexmorphs = p.flexmorphs;
        att.materials = p.materials;

        if (p.hasInheritedLocal)
            att.local = p.inheritedLocal;
        else if (att.type & cm::kAttachIsAbsolute)
            pm::AngleIMatrix(defaultRot, att.local);
        if (p.hasAngles)
            pm::AngleMatrixDeg(p.anglesDeg, att.local);
        else if (p.hasAxes)
            att.local = p.axes;

        // position is scaled like a vertex, and goes in after the rotation.
        // With selectors this is the offset from the vertex average, not the
        // final position (GenerateVertexAveragedAttachments adds the average).
        if (p.hasInheritedLocal && !p.hasOriginOverride) {
            att.local.m[0][3] = p.inheritedLocal.m[0][3];
            att.local.m[1][3] = p.inheritedLocal.m[1][3];
            att.local.m[2][3] = p.inheritedLocal.m[2][3];
        } else {
            const float s = p.noscale ? 1.0f : c.in.scale;
            att.local.m[0][3] = p.origin.x * s;
            att.local.m[1][3] = p.origin.y * s;
            att.local.m[2][3] = p.origin.z * s;
        }

        scripted.push_back(std::move(att));
    }

    // $datamodeljoints may already have appended DMX-sourced attachments; scripted ones always come
    // first
    c.in.attachments.insert(c.in.attachments.begin(), scripted.begin(), scripted.end());
}

// $meshsortorder also orders the bodyparts, since the renderer's outer draw
// loop is the bodypart array. A part ranks by the last-drawn material it holds.
// The choice list inside a part is never touched, so `mesh`/`studio`/`blank`
// keep the indices SetBodygroup's second argument addresses.
static void SortBodyPartsForMeshOrder(ScriptState& c) {
    if (c.in.meshSortOrder.empty())
        return;

    auto partRank = [&](const cm::CompileInput::InBodyPart& bp) {
        int rank = -1;
        for (const auto& im : bp.models)
            for (int mi = 0; im.source && mi < im.source->nummeshes; mi++)
                rank = std::max(rank, cm::MeshSortRank(c.in, im.source->meshindex[mi]));
        return rank;
    };

    std::vector<std::string> before;
    for (const auto& bp : c.in.bodyparts)
        before.push_back(bp.name);

    std::stable_sort(c.in.bodyparts.begin(), c.in.bodyparts.end(),
                     [&](const cm::CompileInput::InBodyPart& a,
                         const cm::CompileInput::InBodyPart& b) {
                         return partRank(a) < partRank(b);
                     });

    for (size_t i = 0; i < before.size(); i++) {
        if (before[i] == c.in.bodyparts[i].name)
            continue;
        std::printf("$meshsortorder reordered $modelgroups - the index SetBodygroup's "
                    "first argument takes has changed:\n");
        for (size_t j = 0; j < c.in.bodyparts.size(); j++) {
            const auto it = std::find(before.begin(), before.end(), c.in.bodyparts[j].name);
            std::printf("  %s: %d -> %d\n", c.in.bodyparts[j].name.c_str(),
                        static_cast<int>(it - before.begin()), static_cast<int>(j));
        }
        break;
    }
}

// A $meshsortorder name no drawn mesh carries orders nothing. Silence there
// would hide a typo as "my layering just didn't work".
static void CheckMeshSortOrder(ScriptState& c) {
    for (const std::string& want : c.in.meshSortOrder) {
        bool found = false;
        for (const auto& bp : c.in.bodyparts)
            for (const auto& im : bp.models)
                for (int mi = 0; im.source && mi < im.source->nummeshes; mi++)
                    found = found || _stricmp(cm::MeshSortMaterialName(
                                                  c.in, im.source->meshindex[mi]).c_str(),
                                              StripExtension(want).c_str()) == 0;
        if (!found)
            pulse::diag::Warnf("$meshsortorder \"%s\" matches no material on any mesh; "
                        "it orders nothing.\n",
                        want.c_str());
    }
}

// The passes that need the whole script read, shared by both script loaders.
bool FinishScript(ScriptState& c, cm::CompileInput& out, std::string* err) {
    if (out.outname.empty()) {
        if (err) *err = c.file + ": no $modelname";
        return false;
    }
    if (!(out.scale > 0.0f)) {
        const std::string text = "the model scale is " + std::to_string(out.scale) + ", so ";
        pulse::diag::WarnAt({c.Path(), 0}, text + (out.scale == 0.0f ? "every vertex lands on the origin"
                                                                     : "the model is mirrored through the origin"));
    }
    // animation-only models (.mdl + .ani, no geometry) are legal; a script with
    // geometry that never groups it is not - the meshes would not ship.
    if (out.bodyparts.empty() && !c.rendermeshes.empty())
        pulse::diag::WarnAt({c.Path(), 0}, "$rendermesh but no $modelgroup");
    if (c.shapelessPhysicsModelLine && !c.dataModelPhysics)
        pulse::diag::WarnAt({c.Path(), c.shapelessPhysicsModelLine}, "$physicsmodel has no $physicsshape");

    // set once every source has been read (the DMX loader latches it on the
    // first model carrying an upAxis attribute)
    out.upAxisY = source::DmxUpAxisY();

    // $renamemorph: before anything below resolves a morph by name
    if (!ApplyMorphRenames(c))
        return false;

    // $wrinklescale: every source, including the merged ones a `mesh` line built,
    // so it never depends on where in the script it was written
    if (!c.wrinkleScales.empty()) {
        for (auto& src : c.in.sources)
            source::ApplyWrinkleScales(*src, c.wrinkleScales);
        for (const source::WrinkleScaleOption& w : c.wrinkleScales)
            if (!w.matched)
                return c.Fail(w.line, "$wrinklescale names \"" + w.shape +
                                          "\", which is not a morph in any $rendermesh");
    }

    // both need every $modelgroup parsed. The sort must run HERE: RegisterFlex
    // below flattens model indices by walking c.in.bodyparts, so permuting them
    // any later leaves every FlexKey::imodel pointing at the wrong model.
    CheckMeshSortOrder(c);
    SortBodyPartsForMeshOrder(c);

    // flex/morph: the automatic per-body DMX rig plus the $flexcontroller /
    // $flexlocalvar / $flexrule / $flexcorrective block. Needs the finished
    // bodygroup list, so it runs here rather than per command.
    {
        std::string flexErr;
        if (!RegisterFlex(out, c.manual, &flexErr, &c.face)) {
            if (err) *err = c.file + ": " + flexErr;
            return false;
        }
    }

    // needs the final rotation/scale, so it runs after everything above
    FinishAttachments(c);
    return true;
}

} // namespace pulse::loader::detail
