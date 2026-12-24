// qcmodel.cpp - $rendermesh, $modelgroup, $model and the rig imports.

#include "qc/qccommands.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "pathcompat.h"
#include "perf.h"
#include "script/dmxrig.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------

bool CmdModelName(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a model name", cmd, name))
        return false;
    return ApplyModelName(c, cmd.line, name);
}

// $wrinklescale <morph> <scale> - bake wrinkle onto that morph wherever it
// appears. Applied once every source is loaded, so it is position-free and a
// mesh that does not have the morph is skipped.
bool CmdWrinkleScale(QcReader& c, const Token& cmd) {
    source::WrinkleScaleOption w;
    w.line = cmd.line;
    if (!c.Want("a morph name", cmd, w.shape) || !c.WantFloat("a wrinkle scale", cmd, w.scale))
        return false;
    c.wrinkleScales.push_back(std::move(w));
    return true;
}

// $rendermesh <name> "file.dmx" [{ ... }] - the rendermeshlist entry. Bones,
// geometry and the raw morph deltas, nothing else: the flex rig behind the deltas
// comes from $datamodelflexes and the DME bone markup from $datamodeljoints.
//
// The optional body edits what comes out of the file, as if the model had been
// re-exported for this one entry (meshedit.h). Every $rendermesh loads its own
// Source whether or not it has a body - see LoadSource.
bool CmdRenderMesh(QcReader& c, const Token& cmd) {
    std::string name, file;
    if (!c.Want("a name", cmd, name) || !c.Want("a source filename", cmd, file))
        return false;
    if (c.rendermeshes.count(name))
        return c.Fail(cmd.line, "duplicate $rendermesh \"" + name + "\"");

    MeshEdit edit;
    edit.name = name;
    if (!c.Eof() && !c.Cur().quoted && c.Cur().text == "{") {
        ++c.pos;
        const std::string where = "$rendermesh \"" + name + "\"";
        for (;;) {
            const Token* t = c.Next();
            if (!t)
                return c.Fail(cmd.line, where + " is missing '}'");
            c.MarkOption();
            if (t->text == "}")
                break;
            const std::string o = Lower(t->text);

            if (o == "$meshedit") {
                if (!ParseEditMesh(c, *t, edit)) return false;
                continue;
            }

            if (o == "$rendermeshcmdlist") {
                std::string list;
                if (!c.Want("a $rendermeshcmdlist name", *t, list))
                    return false;
                auto it = c.rendermeshCmdlists.find(Lower(list));
                if (it == c.rendermeshCmdlists.end())
                    return c.Fail(t->line, where + ": unknown rendermeshcmdlist \"" + list + "\"");
                // parsed as if written inline; the definition rejects nesting
                c.SpliceAt(c.pos, it->second);
                continue;
            }

            if (o == "$exceptionlist") {
                if (!edit.filter.empty())
                    return c.Fail(t->line, where + ": $exceptionlist written twice");
                const Token* n = c.Next();
                if (!n)
                    return c.Fail(t->line, "$exceptionlist expects '{'");
                if (!n->quoted && Lower(n->text) == "exclusive") {
                    c.MarkOption();
                    edit.filter.exclusive = true;
                    n = c.Next();
                } else if (!n->quoted && Lower(n->text) == "inclusive") {
                    c.MarkOption();
                    n = c.Next();
                }
                if (!n || n->text != "{")
                    return c.Fail(t->line, "$exceptionlist expects exclusive, inclusive or '{'");
                for (;;) {
                    const Token* m = c.Next();
                    if (!m)
                        return c.Fail(t->line, "$exceptionlist is missing '}'");
                    if (m->text == "}")
                        break;
                    edit.filter.names.push_back({m->text, false});
                }
                if (edit.filter.names.empty())
                    return c.Fail(t->line, "$exceptionlist is empty");
                continue;
            }

            if (o == "$skeletonedit") {
                if (!ParseEditSkeleton(c, *t, edit)) return false;
                continue;
            }

            if (o == "$use_skeletalaware_decimation") {
                edit.skeletalAwareDecimation = true;
                continue;
            }

            // $decimate <factor> - simplify this render mesh to `factor` of its
            // face count as it loads, the way $lod decimatemodel does per LOD.
            // $decimatemesh <factor> <mesh> [mesh...] - the same, limited to the
            // named DMX/FBX meshes. Both run in script order.
            if (o == "$decimate" || o == "$decimatemesh") {
                float factor = 1.0f;
                if (!c.WantFloat("a factor", *t, factor))
                    return false;
                if (factor <= 0.0f || factor > 1.0f)
                    return c.Fail(t->line, where + ": " + o + " factor must be in (0, 1.0]");
                int tag = -1;
                if (o == "$decimatemesh") {
                    tag = 1;
                    for (const auto& d : edit.decimates)
                        if (d.second >= tag) tag = d.second + 1;
                    if (tag > 255)
                        return c.Fail(t->line, where + ": too many $decimatemesh lines");
                    while (!c.AtCommand() && c.Cur().line == t->line &&
                           !(!c.Cur().quoted && c.Cur().text == "}")) {
                        const Token* m = c.Next();
                        for (const auto& e : edit.filter.tags)
                            if (_stricmp(e.name.c_str(), m->text.c_str()) == 0)
                                return c.Fail(m->line, where + ": mesh \"" + m->text +
                                                           "\" is in more than one $decimatemesh");
                        edit.filter.tags.push_back({m->text, tag});
                    }
                    if (edit.filter.tags.empty() || edit.filter.tags.back().tag != tag)
                        return c.Fail(t->line, where + ": $decimatemesh expects mesh names");
                }
                if (factor < 1.0f)
                    edit.decimates.emplace_back(factor, tag);
                continue;
            }

            if (o == "$nomorph" || o == "$nofacial") {
                edit.noMorph = true;
                continue;
            }

            // $vta "file.vta" { flex "<name>" frame <N> [position <f>] [decay <f>] ... }
            // SMD-only: a DMX carries its delta states itself. A .vta names
            // nothing (what follows `#` on a `time` line is a comment), so each
            // morph is named here and picked by frame index - see smdloader.h.
            if (o == "$vta") {
                if (!edit.vta.empty())
                    return c.Fail(t->line, where + ": $vta written twice");
                if (!c.Want("a .vta filename", *t, edit.vta))
                    return false;
                edit.vtaLine = t->line;
                if (c.Eof() || c.Cur().quoted || c.Cur().text != "{")
                    return c.Fail(t->line, where + ": $vta expects '{' - list the frames to import");
                ++c.pos;
                for (;;) {
                    const Token* m = c.Next();
                    if (!m)
                        return c.Fail(t->line, where + ": $vta is missing '}'");
                    c.MarkOption();
                    if (m->text == "}")
                        break;
                    if (m->quoted || Lower(m->text) != "flex")
                        return c.Fail(m->line,
                                      "$vta: expected flex or '}', got \"" + m->text + "\"");
                    source::VtaFlexOption fo;
                    bool sawFrame = false;
                    if (!c.Want("a flex name", *m, fo.name))
                        return false;
                    while (!c.Eof() && !c.Cur().quoted) {
                        const std::string k = Lower(c.Cur().text);
                        if (k == "frame") {
                            ++c.pos;
                            c.MarkOption();
                            if (!c.WantInt("a frame index", *m, fo.frame))
                                return false;
                            sawFrame = true;
                        } else if (k == "position" || k == "decay") {
                            ++c.pos;
                            c.MarkOption();
                            if (!c.WantFloat(k == "position" ? "a position" : "a decay", *m,
                                             k == "position" ? fo.position : fo.decay))
                                return false;
                        } else {
                            break;
                        }
                    }
                    if (!sawFrame)
                        return c.Fail(m->line, "$vta: flex \"" + fo.name +
                                                   "\" needs a frame <N> - a .vta names nothing");
                    edit.vtaFlexes.push_back(std::move(fo));
                }
                if (edit.vtaFlexes.empty())
                    return c.Fail(t->line, where + ": $vta is empty - it imports nothing");
                continue;
            }

            // $vca "file.vca" [<controller name>] - vertex cache animation. Same file format as
            // $vta; the frames are a playback sequence, not named shapes, so nothing is listed. The
            // controller name defaults to the file's basename.
            if (o == "$vca") {
                if (!edit.vca.empty())
                    return c.Fail(t->line, where + ": $vca written twice");
                if (!c.Want("a .vca filename", *t, edit.vca))
                    return false;
                edit.vcaLine = t->line;
                if (!c.AtCommand() && !(!c.Cur().quoted && c.Cur().text == "}"))
                    edit.vcaName = c.Next()->text;
                if (edit.vcaName.empty())
                    edit.vcaName = StripExtension(pulse::FilePath(edit.vca).filename().string());
                continue;
            }

            return c.Fail(t->line, where + ": expected $rendermeshcmdlist, $exceptionlist, "
                                           "$meshedit, $skeletonedit, $decimate, $decimatemesh, "
                                           "$use_skeletalaware_decimation, $nomorph, "
                                           "$nofacial, $vta, $vca or '}', got \"" + t->text + "\"");
        }
    }

    return ApplyRenderMesh(c, cmd.line, name, file, edit);
}

// $modelgroup/$model <name> <refs...> or { mesh <refs...> | blank ... }.
// Refs are render-mesh aliases or explicit .dmx/.smd/.fbx files.
// Use `name <display>` to disambiguate display names from refs.
bool CmdModelGroup(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    const std::string where = "$modelgroup \"" + name + "\"";
    cm::CompileInput::InBodyPart part;
    part.name = name;

    // One choice: the $rendermesh names to the end of `line`, plus the optional
    // `name <display>`. `defName` is the display name when the line gives none.
    auto meshLine = [&](int line, const std::vector<std::string>& defName) -> bool {
        std::string studio;
        bool named = false;

        // the render meshes this choice draws, to the end of the line - the
        // next `mesh`/`studio`/`blank`/'}' still ends the list, so an old
        // one-per-word line keeps parsing the way it always did
        std::vector<source::Source*> refs;
        std::vector<std::string> refNames;
        while (!c.Eof() && c.Cur().line == line) {
            const Token& r = c.Cur();
            // a one-choice group with nothing to draw is meaningless, so `blank`
            // is an error inline instead of the terminator it is in the block
            if (!r.quoted && !defName.empty() && _stricmp(r.text.c_str(), "blank") == 0)
                return c.Fail(r.line, where + ": blank needs the { } form - an inline "
                                              "$modelgroup is a single choice");
            if (!r.quoted && (r.text == "}" || _stricmp(r.text.c_str(), "mesh") == 0 ||
                              _stricmp(r.text.c_str(), "studio") == 0 ||
                              _stricmp(r.text.c_str(), "blank") == 0))
                break;
            ++c.pos;
            // `name <display>`, anywhere on the line
            if (!r.quoted && _stricmp(r.text.c_str(), "name") == 0) {
                if (named)
                    return c.Fail(r.line, where + ": mesh is named twice");
                if (c.Eof() || c.Cur().line != line ||
                    (!c.Cur().quoted && c.Cur().text == "}"))
                    return c.Fail(r.line, where + ": mesh name expects a display name");
                if (!c.Want("a display name", r, studio))
                    return false;
                named = true;
                continue;
            }
            auto it = c.rendermeshes.find(r.text);
            source::Source* src = it != c.rendermeshes.end() ? it->second : nullptr;
            const std::string ext = Lower(pulse::FilePath(r.text).extension().string());
            if (!src && (ext == ".dmx" || ext == ".smd" || ext == ".fbx")) {
                if (std::find(refNames.begin(), refNames.end(), r.text) != refNames.end())
                    return c.Fail(r.line, where + ": mesh \"" + r.text + "\" is listed twice");
                MeshEdit edit;
                edit.name = r.text;
                src = LoadSource(c, r.text, r.line, /*morphSource=*/true, &edit);
                if (!src)
                    return false;
            }
            if (!src) {
                // A leading non-reference word is the display name.
                if (!named && refs.empty() && defName.empty()) {
                    studio = r.text;
                    named = true;
                    continue;
                }
                return c.Fail(r.line,
                              where + " references unknown rendermesh \"" + r.text +
                              "\"; direct source files require .smd, .dmx or .fbx");
            }
            if (std::find(refs.begin(), refs.end(), src) != refs.end())
                return c.Fail(r.line, where + ": mesh \"" + r.text + "\" is listed twice");
            refs.push_back(src);
            refNames.push_back(r.text);
        }
        return ApplyModelChoice(c, line, where, refs, refNames, defName, named, studio, part);
    };

    const Token* brace = c.Next();
    if (!brace)
        return c.Fail(cmd.line, "$modelgroup expects '{' or a $rendermesh name after the name");
    if (brace->text != "{") {
        // inline form - one choice on the command's own line, named after the group
        --c.pos;
        if (!meshLine(brace->line, {name}))
            return false;
        c.in.bodyparts.push_back(std::move(part));
        return true;
    }

    for (;;) {
        const Token* t = c.Next();
        if (!t)
            return c.Fail(cmd.line, where + " is missing '}'");
        c.MarkOption();
        if (t->text == "}")
            break;

        if (!t->quoted && _stricmp(t->text.c_str(), "blank") == 0) {
            cm::CompileInput::InModel model;
            model.name = "blank";
            model.source = nullptr;
            part.models.push_back(std::move(model));
            continue;
        }
        if (!t->quoted && (_stricmp(t->text.c_str(), "mesh") == 0 ||
                           _stricmp(t->text.c_str(), "studio") == 0)) {
            if (!meshLine(t->line, {}))
                return false;
            continue;
        }
        return c.Fail(t->line,
                      where + ": expected mesh, studio, blank or '}', got \"" + t->text + "\"");
    }
    c.in.bodyparts.push_back(std::move(part));
    return true;
}

// $modelgrouppreset <name> { <modelgroup> <choice index> ... }
//
// A named body value the engine can switch to. The group names are resolved in Compile, not here,
// so the presets may sit above the $modelgroup blocks they name.
bool CmdModelGroupPreset(QcReader& c, const Token& cmd) {
    cm::CompileInput::InBodyGroupPreset preset;
    if (!c.Want("a name", cmd, preset.name))
        return false;
    for (const auto& p : c.in.bodygrouppresets)
        if (p.name == preset.name)
            return c.Fail(cmd.line, "$modelgrouppreset \"" + preset.name + "\" already exists");

    const Token* brace = c.Next();
    if (!brace || brace->text != "{")
        return c.Fail(cmd.line, "$modelgrouppreset expects '{' after the name");

    const std::string where = "$modelgrouppreset \"" + preset.name + "\"";
    for (;;) {
        const Token* t = c.Next();
        if (!t)
            return c.Fail(cmd.line, where + " is missing '}'");
        if (!t->quoted && t->text == "}")
            break;
        int choice = 0;
        if (!c.WantInt("a choice index", cmd, choice))
            return false;
        preset.choices.emplace_back(t->text, choice);
    }
    if (preset.choices.empty())
        return c.Fail(cmd.line, where + ": expects at least one $modelgroup name and index");
    c.in.bodygrouppresets.push_back(std::move(preset));
    return true;
}

// ---------------------------------------------------------------------------
// $datamodeljoints / $datamodelflexes: import rig markup / a flex rig from any DMX. First definition
// wins; an already declared hitbox set only gains hitboxes for bones it has none on. An entry with
// no matching bone is dropped, except a hitbox, which is a hard error.
// ---------------------------------------------------------------------------

// $datamodeljoints <file> [jigglebones] [proceduralbones] [hitboxes]
//                        [attachments]
bool CmdDataModelJoints(QcReader& c, const Token& cmd) {
    std::string file;
    if (!c.Want("a source filename", cmd, file))
        return false;

    bool jiggle = false, procedural = false, hitboxes = false, attachments = false;
    while (!c.AtCommand()) {
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const std::string o = Lower(t.text);
        if (o == "jigglebones")
            jiggle = true;
        else if (o == "proceduralbones")
            procedural = true;
        else if (o == "hitboxes")
            hitboxes = true;
        else if (o == "attachments")
            attachments = true;
        else
            return c.Fail(t.line, "$datamodeljoints: expected jigglebones, proceduralbones, "
                                  "hitboxes or attachments, got \"" + t.text + "\"");
    }
    if (!jiggle && !procedural && !hitboxes && !attachments)
        jiggle = procedural = hitboxes = attachments = true; // no list = the whole rig

    return ApplyDataModelJoints(c, cmd.line, file, jiggle, procedural, hitboxes, attachments);
}

// Merge one loaded rig into the script-wide one. Raw control indices are
// rebased onto the merged control list; a control or remap a PREVIOUS
// $datamodelflexes already contributed is reused rather than duplicated, while
// this file's own list is taken as it stands (its indices are its own).
static void MergeFlexRig(source::FlexRig& dst, const source::FlexRig& src, bool controllers,
                  bool correctives, bool dominators, bool rules) {
    std::vector<int> rebase(src.controls.size(), -1);
    if (controllers) {
        const size_t oldControls = dst.controls.size();
        const size_t oldRemaps = dst.remaps.size();
        for (size_t i = 0; i < src.controls.size(); ++i) {
            int found = -1;
            for (size_t j = 0; j < oldControls; ++j) {
                if (_stricmp(dst.controls[j].name.c_str(), src.controls[i].name.c_str()) == 0) {
                    found = static_cast<int>(j);
                    break;
                }
            }
            if (found < 0) {
                dst.controls.push_back(src.controls[i]);
                found = static_cast<int>(dst.controls.size()) - 1;
            }
            rebase[i] = found;
        }
        for (const source::ControllerRemap& r : src.remaps) {
            bool dup = false;
            for (size_t j = 0; j < oldRemaps; ++j) {
                if (_stricmp(dst.remaps[j].name.c_str(), r.name.c_str()) == 0) {
                    dup = true;
                    break;
                }
            }
            if (!dup)
                dst.remaps.push_back(r);
        }
    }

    if (correctives) {
        const size_t oldCorrectives = dst.correctives.size();
        for (const source::FlexRig::Corrective& cor : src.correctives) {
            bool dup = false; // a corrective a PREVIOUS merge already contributed
            for (size_t j = 0; j < oldCorrectives; ++j)
                if (_stricmp(dst.correctives[j].delta.c_str(), cor.delta.c_str()) == 0) {
                    dup = true;
                    break;
                }
            if (dup)
                continue;
            source::FlexRig::Corrective out;
            out.delta = cor.delta;
            for (int k : cor.combination)
                out.combination.push_back(rebase[k]);
            if (dominators) {
                for (const std::vector<int>& dom : cor.dominators) {
                    std::vector<int> mapped;
                    for (int k : dom)
                        mapped.push_back(rebase[k]);
                    out.dominators.push_back(std::move(mapped));
                }
            }
            dst.correctives.push_back(std::move(out));
        }
    }

    if (rules) {
        dst.hasRules = dst.hasRules || src.hasRules;
        for (const source::SrcFlexRule& r : src.rules)
            dst.rules.push_back(r);
    }
}

// $datamodelflexes <file> [flexcontroller] [flexcorrective] [flexdominator]
//                        [flexrule]
bool CmdDataModelFlexes(QcReader& c, const Token& cmd) {
    std::string file;
    if (!c.Want("a source filename", cmd, file))
        return false;

    bool controllers = false, correctives = false, dominators = false, rules = false;
    while (!c.AtCommand()) {
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        const std::string o = Lower(t.text);
        if (o == "flexcontroller")
            controllers = true;
        else if (o == "flexcorrective")
            correctives = true;
        else if (o == "flexdominator")
            dominators = true;
        else if (o == "flexrule")
            rules = true;
        else
            return c.Fail(t.line, "$datamodelflexes: expected flexcontroller, flexcorrective, "
                                  "flexdominator or flexrule, got \"" + t.text + "\"");
    }
    if (!controllers && !correctives && !dominators && !rules)
        controllers = correctives = dominators = rules = true; // no list = the whole rig

    // A corrective FETCHes the controllers it combines and a dominator is only
    // ever a tail on a corrective's rule, so neither stands alone.
    if (correctives && !controllers)
        return c.Fail(cmd.line, "$datamodelflexes: flexcorrective needs flexcontroller - a "
                                "corrective rule fetches the controllers it combines");
    if (dominators && !correctives)
        return c.Fail(cmd.line, "$datamodelflexes: flexdominator needs flexcorrective - a "
                                "domination is a tail on a corrective's rule");

    const std::string resolved = WithDmxExtension(file);
    const std::string what = "flexes (" + RigImportList({{controllers, "flexcontroller"},
                                                         {correctives, "flexcorrective"},
                                                         {dominators, "flexdominator"},
                                                         {rules, "flexrule"}}) + ")";
    source::FlexRig rig;
    std::string err;
    auto dm = LoadRigDmx(c, cmd.line, resolved, what);
    if (!dm)
        return false;
    if (!source::LoadDmxFlexRig(*dm, rig, &err))
        return c.Fail(cmd.line, "$datamodelflexes \"" + file + "\": " + err);
    MergeFlexRig(c.manual.datamodel, rig, controllers, correctives, dominators, rules);
    return true;
}

// Load a direct file as a private morph Source (reverse/scale applied). For a
// DMX it auto-imports the joints, and the flex rig too unless suppressed
// (legacy noautodmxrules) - the morph deltas stay on the Source either way.
// `file` must already be extension-resolved. null return = failure (reported).
static source::Source* LoadStudioSource(QcReader& c, const Token& entry, const std::string& file,
                                 bool flip, float importScale, bool importFlexRig) {
    MeshEdit edit;
    edit.name = file;
    const float defaultScale = c.in.scale;
    c.in.scale = importScale;
    source::Source* src = LoadSource(c, file, entry.line, /*morphSource=*/true, &edit);
    c.in.scale = defaultScale;
    if (!src)
        return nullptr;
    if (flip)
        source::FlipNormals(*src);
    if (!IsSmdPath(file) && !IsFbxPath(file)) {
        auto dm = LoadRigDmx(c, entry.line, file, "studio rig");
        if (!dm)
            return nullptr;
        source::FlexRig rig;
        std::string err;
        if (!LoadDmxJoints(*dm, c.in, true, true, true, true, &err) ||
            (importFlexRig && !source::LoadDmxFlexRig(*dm, rig, &err))) {
            c.Fail(entry.line, "\"" + file + "\": " + err);
            return nullptr;
        }
        if (importFlexRig)
            MergeFlexRig(c.manual.datamodel, rig, true, true, true, true);
    }
    return src;
}

struct StudioOptions {
    bool flip = false;
    float scale = 1.0f;
};

// The options after a studio filename: reverse, scale <f>, faces <a> <b>, bias <x>, subd. The last
// three are read and ignored. 1 = consumed, 0 = not a studio option, -1 = parse error.
static int ParseStudioOption(QcReader& c, const std::string& where, const Token& option, StudioOptions& out) {
    if (option.quoted)
        return 0;

    const std::string o = Lower(option.text);
    float ignored = 0.0f;
    if (o == "reverse") {
        out.flip = true;
        return 1;
    }
    if (o == "scale") {
        if (!c.WantFloat("an import scale", option, out.scale))
            return -1;
        if (std::isfinite(out.scale) && out.scale > 0.0f)
            return 1;
        c.Fail(option.line, where + ": scale must be finite and greater than 0");
        return -1;
    }
    if (o == "faces")
        return c.WantFloat("a faces arg", option, ignored) &&
               c.WantFloat("a faces arg", option, ignored) ? 1 : -1;
    if (o == "bias")
        return c.WantFloat("a bias arg", option, ignored) ? 1 : -1;
    return o == "subd" ? 1 : 0;
}

// $body and $bodygroup load private, file-only choices with automatic DMX rig imports.
bool CmdLegacyBody(QcReader& c, const Token& cmd) {
    cm::CompileInput::InBodyPart part;
    if (!c.Want("a name", cmd, part.name))
        return false;
    const std::string where = cmd.text + " \"" + part.name + "\"";

    auto studio = [&](const Token& entry, bool inlineBody) -> bool {
        if (c.AtCommand() || (!c.Cur().quoted &&
            (c.Cur().text == "{" || c.Cur().text == "}")))
            return c.Fail(entry.line, where + ": studio expects a source filename");
        std::string file;
        if (!c.Want("a source filename", entry, file))
            return false;
        file = WithSourceExtension(c, file);
        StudioOptions options;
        options.scale = c.in.scale;
        while (!c.AtCommand() && (c.Cur().quoted || c.Cur().text != "}")) {
            const Token option = *c.Next();
            c.MarkOption();
            const int parsed = ParseStudioOption(c, where, option, options);
            if (parsed < 0)
                return false;
            if (parsed > 0)
                continue;
            if (inlineBody)
                return c.Fail(option.line, where + ": expected reverse, scale, faces, bias or subd; "
                                                   "use $rendermesh and $modelgroup for mesh edits");
            --c.pos; // the next $bodygroup entry
            break;
        }

        source::Source* src = LoadStudioSource(c, entry, file, options.flip, options.scale,
                                               /*importFlexRig=*/true);
        if (!src)
            return false;
        cm::CompileInput::InModel model;
        model.name = inlineBody ? part.name : cm::ChoiceName({file});
        model.source = src;
        part.models.push_back(std::move(model));
        return true;
    };

    if (_stricmp(cmd.text.c_str(), "$body") == 0) {
        if (!studio(cmd, true))
            return false;
    } else {
        const Token* brace = c.Next();
        if (!brace || brace->quoted || brace->text != "{")
            return c.Fail(cmd.line, where + " expects '{'");
        for (;;) {
            const Token* t = c.Next();
            if (!t)
                return c.Fail(cmd.line, where + " is missing '}'");
            c.MarkOption();
            if (!t->quoted && t->text == "}")
                break;
            if (!t->quoted && _stricmp(t->text.c_str(), "studio") == 0) {
                if (!studio(*t, false))
                    return false;
            } else if (!t->quoted && _stricmp(t->text.c_str(), "blank") == 0) {
                cm::CompileInput::InModel model;
                model.name = "blank";
                model.source = nullptr;
                part.models.push_back(std::move(model));
            } else {
                return c.Fail(t->line, where + ": expected studio <file>, blank or '}'; "
                                              "use $rendermesh and $modelgroup for mesh edits");
            }
        }
    }
    if (part.models.empty())
        return c.Fail(cmd.line, where + " expects at least one choice");
    c.in.bodyparts.push_back(std::move(part));
    return true;
}

// $model <name> <sourcefile> [reverse] [scale <f>] [subd|faces a b|bias x]
//        [ { <face / flex options> } ]
// The legacy single-mesh body part: one direct file (never a $rendermesh), an
// auto DMX rig import like $body, and a block of face/flex markup. noautodmxrules
// drops only the flex-rig import (the deltas stay). Every flex/eye option is
// GLOBAL, as in stock studiomdl - it can reach other bodies' flexes, the
// accepted trade. VTA options (flexfile/flex/flexpair/defaultflex/vcafile and the
// frame-addressed eyelid) are SMD-only; a DMX carries its own delta states.
bool CmdModel(QcReader& c, const Token& cmd) {
    cm::CompileInput::InBodyPart part;
    if (!c.Want("a name", cmd, part.name))
        return false;
    const std::string where = cmd.text + " \"" + part.name + "\"";

    std::string file;
    if (!c.Want("a source filename", cmd, file))
        return false;
    file = WithSourceExtension(c, file);

    // inline studio flags up to the '{' or the next command
    StudioOptions options;
    options.scale = c.in.scale;
    while (!c.AtCommand() && (c.Cur().quoted || c.Cur().text != "{")) {
        const Token option = *c.Next();
        c.MarkOption();
        const int parsed = ParseStudioOption(c, where, option, options);
        if (parsed < 0)
            return false;
        if (parsed == 0)
            return c.Fail(option.line, where + ": expected reverse/scale/subd/faces/bias or '{', "
                                               "got \"" + option.text + "\"");
    }

    // A '{' block? Pre-scan it for noautodmxrules before the rig import decides whether to pull the
    // flex rig.
    const bool hasBlock = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    bool importFlexRig = true;
    if (hasBlock) {
        int depth = 0;
        for (size_t i = c.pos; i < c.toks.size(); ++i) {
            const Token& t = c.toks[i];
            if (t.quoted)
                continue;
            if (t.text == "{") {
                depth++;
            } else if (t.text == "}") {
                if (--depth == 0)
                    break;
            } else if (Lower(t.text) == "noautodmxrules") {
                importFlexRig = false;
                break;
            }
        }
    }

    source::Source* src =
        LoadStudioSource(c, cmd, file, options.flip, options.scale, importFlexRig);
    if (!src)
        return false;
    cm::CompileInput::InModel model;
    model.name = part.name;
    model.source = src;
    part.models.push_back(std::move(model));
    c.in.bodyparts.push_back(std::move(part));

    if (!hasBlock)
        return true;
    ++c.pos; // consume '{'

    static const char* kLidSlot[3] = {"lowerer", "neutral", "raiser"};
    std::string flexfile;                                    // current flex VTA
    std::map<std::string, std::vector<source::VtaFlexOption>> vtaByFile; // file -> shapes
    std::string vcaFile, vcaName;
    int vtaLine = 0, vcaLine = 0;

    auto atEnd = [&] { return c.Eof() || (!c.Cur().quoted && c.Cur().text == "}"); };
    auto sameLine = [&](int line) { return !atEnd() && c.Cur().line == line; };

    auto isModelOption = [](const std::string& lo) {
        return lo == "eyeball" || lo == "eyelid" || lo == "dmxeyelid" || lo == "flexfile" ||
               lo == "flex" || lo == "flexpair" || lo == "defaultflex" || lo == "vcafile" ||
               lo == "localvar" || lo == "mouth" || lo == "flexcontroller" ||
               lo == "noautodmxrules" || lo == "attachment" || lo == "spherenormals";
    };
    // A `%name =` at the cursor starts a NEW rule; a bare `%name` is a fetch
    // operand, so a rule expression reads across lines until the next statement.
    auto startsNewRule = [&]() -> bool {
        if (c.Eof() || c.Cur().quoted || c.Cur().text.empty() || c.Cur().text[0] != '%')
            return false;
        const size_t eqAt = c.Cur().text.size() > 1 ? c.pos + 1 : c.pos + 2;
        return eqAt < c.toks.size() && !c.toks[eqAt].quoted && c.toks[eqAt].text == "=";
    };

    // `flexfile "file" { ... }` groups its flex lines in a nested brace, so track
    // depth: the model block ends only when the outer '}' brings it back to 0.
    int depth = 1;
    for (;;) {
        const Token* tp = c.Next();
        if (!tp)
            return c.Fail(cmd.line, where + " is missing '}'");
        c.MarkOption();
        if (!tp->quoted && tp->text == "{") { depth++; continue; }
        if (!tp->quoted && tp->text == "}") { if (--depth == 0) break; continue; }
        const Token t = *tp;
        const std::string o = Lower(t.text);

        // %<name> = <expr>  -> a global flex rule (same as $flexrule)
        if (!t.quoted && !t.text.empty() && t.text[0] == '%') {
            ManualFlex::Rule rule;
            rule.name = t.text == "%" ? "" : t.text.substr(1);
            if (rule.name.empty() && !c.Want("a morph name after '%'", t, rule.name))
                return false;
            std::string eq;
            if (!c.Want("'=' after the morph name", t, eq))
                return false;
            if (eq != "=")
                return c.Fail(t.line, where + ": flex rule expects '=' after \"" + rule.name + "\"");
            // multi-line: read until the next statement (new rule, option, '}', command)
            while (!c.Eof()) {
                const Token& cur = c.Cur();
                if (!cur.quoted &&
                    (cur.text == "}" || cur.text == "{" || cur.text[0] == '$' ||
                     startsNewRule() || isModelOption(Lower(cur.text))))
                    break;
                if (!cur.quoted && cur.text == "\\\\") {
                    ++c.pos;
                    continue;
                }
                if (!rule.expr.empty())
                    rule.expr += ' ';
                rule.expr += c.Next()->text;
            }
            if (rule.expr.empty())
                return c.Fail(t.line, where + ": flex rule \"" + rule.name + "\" has no expression");
            c.manual.rules.push_back(std::move(rule));
            continue;
        }

        // eyeball <name> <bone> <x y z> <material> <diameter> <angle> <iris> <pupil>
        if (o == "eyeball") {
            FaceMarkup::Entry e;
            e.kind = FaceMarkup::Kind::Eyeball;
            std::string iris;
            if (!c.Want("an eyeball name", t, e.eyeball.name) ||
                !c.Want("a bone name", t, e.eyeball.bonename) ||
                !c.WantFloat("an origin x", t, e.eyeball.origin.x) ||
                !c.WantFloat("an origin y", t, e.eyeball.origin.y) ||
                !c.WantFloat("an origin z", t, e.eyeball.origin.z) ||
                !c.Want("a material name", t, e.eyeball.material) ||
                !c.WantFloat("a diameter", t, e.eyeball.diameter) ||
                !c.WantFloat("an angle in degrees", t, e.eyeball.angle) ||
                !c.Want("an iris material", t, iris) || // read and discarded, like stock studiomdl
                !c.WantFloat("a pupil scale", t, e.eyeball.pupilscale))
                return false;
            c.face.entries.push_back(std::move(e));
            continue;
        }

        // flexcontroller <type> [range min max] <name>...  (same as $flexcontroller)
        if (o == "flexcontroller") {
            std::string group;
            if (!c.Want("a controller group", t, group))
                return false;
            float rMin = 0.0f, rMax = 1.0f;
            int names = 0;
            while (sameLine(t.line)) {
                const Token& n = *c.Next();
                if (!n.quoted && _stricmp(n.text.c_str(), "range") == 0) {
                    c.MarkOption();
                    if (!c.WantFloat("a range min", t, rMin) ||
                        !c.WantFloat("a range max", t, rMax))
                        return false;
                    continue;
                }
                c.manual.controllers.push_back({n.text, group, rMin, rMax});
                names++;
            }
            if (names == 0)
                return c.Fail(t.line, where + ": flexcontroller \"" + group +
                                          "\" expects at least one controller name");
            continue;
        }

        // localvar <name>...  (same as $flexlocalvar)
        if (o == "localvar") {
            int names = 0;
            while (sameLine(t.line)) {
                ManualFlex::Rule rule;
                rule.name = c.Next()->text;
                rule.localvar = true;
                c.manual.rules.push_back(std::move(rule));
                names++;
            }
            if (names == 0)
                return c.Fail(t.line, where + ": localvar expects at least one name");
            continue;
        }

        // mouth <index> <controller> <bone> <forward x y z>  (index is implicit
        // in this compiler - declaration order - so it is read and ignored)
        if (o == "mouth") {
            int index;
            FaceMarkup::Entry e;
            e.kind = FaceMarkup::Kind::Mouth;
            if (!c.WantInt("a mouth index", t, index) ||
                !c.Want("a flex controller name", t, e.mouth.controller) ||
                !c.Want("a bone name", t, e.mouth.bonename) ||
                !c.WantFloat("a forward x", t, e.mouth.forward.x) ||
                !c.WantFloat("a forward y", t, e.mouth.forward.y) ||
                !c.WantFloat("a forward z", t, e.mouth.forward.z))
                return false;
            c.face.entries.push_back(std::move(e));
            continue;
        }

        // flexfile <file> - the VTA the following flex/flexpair/defaultflex read
        if (o == "flexfile") {
            if (!c.Want("a .vta filename", t, flexfile))
                return false;
            vtaLine = t.line;
            continue;
        }

        // flex/flexpair/defaultflex <name> [<split>] frame <N> [position f] [decay f] [split f]
        // Each names one VTA frame. A flexpair's split makes <name>L and <name>R; on a flex it
        // keeps one side of the face.
        if (o == "flex" || o == "flexpair" || o == "defaultflex") {
            if (flexfile.empty())
                return c.Fail(t.line, where + ": " + o + " needs a `flexfile <file>` before it");
            source::VtaFlexOption fo;
            float split = 0.0f;
            if (o == "defaultflex") {
                fo.name = "default";
            } else if (!c.Want("a flex name", t, fo.name)) {
                return false;
            }
            if (o == "flexpair") {
                if (!c.WantFloat("a pair split", t, split))
                    return false;
            }
            bool sawFrame = false;
            while (sameLine(t.line)) {
                const std::string k = Lower(c.Cur().text);
                if (k == "frame") {
                    ++c.pos;
                    c.MarkOption();
                    if (!c.WantInt("a frame index", t, fo.frame))
                        return false;
                    sawFrame = true;
                } else if (k == "position") {
                    ++c.pos;
                    c.MarkOption();
                    if (!c.WantFloat("a position", t, fo.position))
                        return false;
                } else if (k == "decay") {
                    ++c.pos;
                    c.MarkOption();
                    if (!c.WantFloat("a decay", t, fo.decay))
                        return false;
                } else if (k == "split") {
                    ++c.pos;
                    c.MarkOption();
                    if (!c.WantFloat("a split", t, split))
                        return false;
                } else {
                    break;
                }
            }
            if (!sawFrame)
                return c.Fail(t.line, where + ": " + o + " \"" + fo.name +
                                          "\" needs a frame <N> - a .vta names nothing");
            if (fo.frame == 0)
                continue; // frame 0 is the VTA basis (the rest pose), not a delta
            if (o != "flexpair")
                fo.split = split;
            else if (split != 0.0f)
                c.manual.stereoSplits.push_back({fo.name, split});
            vtaByFile[flexfile].push_back(std::move(fo));
            continue;
        }

        // vcafile <file> [controller] - a baked VTA sequence, the mesh's only flex
        if (o == "vcafile") {
            if (!vcaFile.empty())
                return c.Fail(t.line, where + ": vcafile written twice");
            if (!c.Want("a .vca filename", t, vcaFile))
                return false;
            vcaLine = t.line;
            if (sameLine(t.line))
                vcaName = c.Next()->text;
            if (vcaName.empty())
                vcaName = StripExtension(pulse::FilePath(vcaFile).filename().string());
            continue;
        }

        // dmxeyelid <upper|lower> <file> lowerer <d|-> <t> neutral <d|-> <t>
        //           raiser <d|-> <t> [split s] (righteyeball n lefteyeball n | eyeball n)
        // Deltas resolve by name against this model's morphs; the file is the
        // source they came from. Maps straight to the $eyelid registration.
        if (o == "dmxeyelid") {
            std::string type, dmxfile;
            if (!c.Want("\"upper\" or \"lower\"", t, type) ||
                !c.Want("a source filename", t, dmxfile)) // where the deltas came from
                return false;
            FaceMarkup::Entry e;
            e.kind = FaceMarkup::Kind::Eyelid;
            const char dtc = type.empty() ? '?' : static_cast<char>(std::tolower(type[0]));
            if (dtc == 'u')      e.eyelid.upper = true;
            else if (dtc == 'l') e.eyelid.upper = false;
            else return c.Fail(t.line, where + ": dmxeyelid type must be upper or lower");
            bool haveSlot[3] = {false, false, false};
            while (sameLine(t.line)) {
                const Token& k = *c.Next();
                c.MarkOption();
                const std::string ko = Lower(k.text);
                int slot = -1;
                for (int i = 0; i < 3; ++i)
                    if (ko == kLidSlot[i]) { slot = i; break; }
                if (slot >= 0) {
                    if (!c.Want("a delta name or \"-\"", t, e.eyelid.delta[slot]) ||
                        !c.WantFloat("a lid target", t, e.eyelid.target[slot]))
                        return false;
                    if (e.eyelid.delta[slot] == "-")
                        e.eyelid.delta[slot].clear();
                    e.eyelid.target[slot] *= c.in.scale;
                    haveSlot[slot] = true;
                } else if (ko == "split") {
                    if (!c.WantFloat("a split distance", t, e.eyelid.split)) return false;
                } else if (ko == "flexdesc") {
                    if (!c.Want("a flexdesc name", t, e.eyelid.basedesc)) return false;
                } else if (ko == "eyeball") {
                    if (!c.Want("an eyeball name", t, e.eyelid.eyeball)) return false;
                } else if (ko == "righteyeball") {
                    if (!c.Want("an eyeball name", t, e.eyelid.righteyeball)) return false;
                } else if (ko == "lefteyeball") {
                    if (!c.Want("an eyeball name", t, e.eyelid.lefteyeball)) return false;
                } else {
                    return c.Fail(k.line, where + ": dmxeyelid unknown option \"" + k.text + "\"");
                }
            }
            for (int i = 0; i < 3; ++i)
                if (!haveSlot[i])
                    return c.Fail(t.line, where + ": dmxeyelid " + type + " missing `" +
                                              kLidSlot[i] + " <delta> <target>`");
            const bool mono = !e.eyelid.eyeball.empty();
            if (!mono && (e.eyelid.righteyeball.empty() || e.eyelid.lefteyeball.empty()))
                return c.Fail(t.line, where +
                                          ": dmxeyelid needs `eyeball` or both "
                                          "`righteyeball`/`lefteyeball`");
            c.face.entries.push_back(std::move(e));
            continue;
        }

        // eyelid <upperN|lowerN> <vtafile> lowerer <frame|-> <t> neutral <frame|-> <t>
        //        raiser <frame|-> <t> [split s] eyeball <name>
        // The frame-addressed VTA form: type is decided by its first char, its full
        // string is the lid desc base. Each present frame loads as a named delta
        // (<type>_lid_<slot>) so it resolves by name like dmxeyelid.
        if (o == "eyelid") {
            std::string type, vtafile;
            if (!c.Want("\"upper\" or \"lower\"", t, type) ||
                !c.Want("a .vta filename", t, vtafile))
                return false;
            FaceMarkup::Entry e;
            e.kind = FaceMarkup::Kind::Eyelid;
            const char etc = type.empty() ? '?' : static_cast<char>(std::tolower(type[0]));
            if (etc == 'u')      e.eyelid.upper = true;
            else if (etc == 'l') e.eyelid.upper = false;
            else return c.Fail(t.line, where + ": eyelid type must start with upper or lower");
            int frame[3] = {-1, -1, -1};
            bool haveSlot[3] = {false, false, false};
            while (sameLine(t.line)) {
                const Token& k = *c.Next();
                c.MarkOption();
                const std::string ko = Lower(k.text);
                int slot = -1;
                for (int i = 0; i < 3; ++i)
                    if (ko == kLidSlot[i]) { slot = i; break; }
                if (slot >= 0) {
                    if (c.Cur().text == "-") {
                        ++c.pos;
                        frame[slot] = -1;
                    } else if (!c.WantInt("a frame index", t, frame[slot])) {
                        return false;
                    }
                    if (!c.WantFloat("a lid target", t, e.eyelid.target[slot]))
                        return false;
                    e.eyelid.target[slot] *= c.in.scale;
                    haveSlot[slot] = true;
                } else if (ko == "split") {
                    if (!c.WantFloat("a split distance", t, e.eyelid.split)) return false;
                } else if (ko == "eyeball") {
                    if (!c.Want("an eyeball name", t, e.eyelid.eyeball)) return false;
                } else {
                    return c.Fail(k.line, where + ": eyelid unknown option \"" + k.text + "\"");
                }
            }
            for (int i = 0; i < 3; ++i)
                if (!haveSlot[i])
                    return c.Fail(t.line, where + ": eyelid " + type + " missing `" +
                                              kLidSlot[i] + " <frame> <target>`");
            if (e.eyelid.eyeball.empty())
                return c.Fail(t.line, where + ": the VTA eyelid form needs `eyeball <name>`");
            e.eyelid.basedesc = type; // e.g. "upper_right" - stock studiomdl's lid desc base
            for (int i = 0; i < 3; ++i) {
                if (frame[i] <= 0)
                    continue; // "-" or frame 0 (the basis) = a pose with no vertex data
                source::VtaFlexOption fo;
                fo.name = e.eyelid.basedesc + "_lid_" + kLidSlot[i];
                fo.frame = frame[i];
                e.eyelid.delta[i] = fo.name;
                vtaByFile[vtafile].push_back(std::move(fo));
            }
            c.face.entries.push_back(std::move(e));
            continue;
        }

        if (o == "noautodmxrules")
            continue; // handled by the pre-scan above
        if (o == "attachment")
            continue; // no-op inside $model, as in stock studiomdl
        if (o == "spherenormals") {
            std::string mat;
            float x, y, z;
            if (!c.Want("a material name", t, mat) || !c.WantFloat("x", t, x) ||
                !c.WantFloat("y", t, y) || !c.WantFloat("z", t, z))
                return false; // consumed and ignored
            continue;
        }

        return c.Fail(t.line, where + ": unknown model option \"" + t.text + "\"");
    }

    // Load the collected VTA / VCA morphs against the source (SMD-only). The
    // import scale must match the one the mesh was loaded with.
    if (!vcaFile.empty() && !vtaByFile.empty())
        return c.Fail(vcaLine, where + ": vcafile must be the only flex source");
    if ((!vtaByFile.empty() || !vcaFile.empty()) && !IsSmdPath(src->filename))
        return c.Fail(cmd.line, where + ": flexfile/flex/eyelid/vcafile are SMD-only - a DMX "
                                        "mesh carries its own delta states");
    for (auto& kv : vtaByFile) {
        std::vector<fs::path> tried;
        const fs::path full = FindSourceFile(c, kv.first, &tried);
        if (full.empty())
            return FailMissing(c, vtaLine, "cannot find \"" + kv.first + "\"", tried);
        std::string err;
        PULSE_PERF("load", "vta -> morphs");
        if (!source::LoadVtaMorphs(full.string(), *src, options.scale, kv.second, &err))
            return c.Fail(vtaLine, "cannot load \"" + full.string() + "\": " + err);
    }
    if (!vcaFile.empty()) {
        std::vector<fs::path> tried;
        const fs::path full = FindSourceFile(c, vcaFile, &tried);
        if (full.empty())
            return FailMissing(c, vcaLine, "cannot find \"" + vcaFile + "\"", tried);
        std::string err;
        if (!source::LoadVcaMorphs(full.string(), *src, options.scale, vcaName, &err))
            return c.Fail(vcaLine, "cannot load \"" + full.string() + "\": " + err);
    }
    return true;
}

// $rendermeshcmdlist <name> { <$rendermesh body options> ... } - raw tokens that
// `$rendermeshcmdlist <name>` splices into a $rendermesh body. Names match
// case-insensitively; $exceptionlist is per-mesh and not allowed here.
bool CmdRenderMeshCmdList(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    const std::string key = Lower(name);
    if (c.rendermeshCmdlists.count(key))
        return c.Fail(cmd.line, "duplicate $rendermeshcmdlist \"" + name + "\"");
    if (!WantOpenBrace(c, cmd, cmd.text))
        return false;

    const std::string where = "$rendermeshcmdlist \"" + name + "\"";
    std::vector<Token> body;
    const bool savedRaw = c.rawCollect;
    c.rawCollect = true;
    int depth = 0;
    for (;;) {
        if (c.Eof()) {
            c.rawCollect = savedRaw;
            return c.Fail(cmd.line, where + " is missing '}'");
        }
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "{")
            ++depth;
        if (!t.quoted && t.text == "}" && depth-- == 0)
            break;
        if (!t.quoted && _stricmp(t.text.c_str(), "$rendermeshcmdlist") == 0) {
            c.rawCollect = savedRaw;
            return c.Fail(t.line, where + " cannot nest a $rendermeshcmdlist");
        }
        if (!t.quoted && _stricmp(t.text.c_str(), "$exceptionlist") == 0) {
            c.rawCollect = savedRaw;
            return c.Fail(t.line, where + ": $exceptionlist is not supported in a cmdlist");
        }
        body.push_back(t);
    }
    c.rawCollect = savedRaw;
    c.rendermeshCmdlists[key] = std::move(body);
    return true;
}

} // namespace pulse::loader::detail
