// qcmaterials.cpp - materials, skins and LODs.

#include "qc/qccommands.h"

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// $cdmaterials "path" ["path" ...] - takes every path up to the next command.
bool CmdCdMaterials(QcReader& c, const Token& cmd) {
    std::string first;
    if (!c.Want("a material path", cmd, first))
        return false;
    c.in.cdmaterials.push_back(first);
    while (!c.AtCommand())
        c.in.cdmaterials.push_back(c.toks[c.pos++].text);
    return true;
}

// $renamematerial <from> <to> - rewrite one loaded texture's name, so it must come after the
// $body/$model that loaded it. Exact (case-insensitive) match first, then a substring fallback,
// matching stock studiomdl.
bool CmdRenameMaterial(QcReader& c, const Token& cmd) {
    std::string from, to;
    if (!c.Want("a material name", cmd, from) ||
        !c.Want("a replacement material", cmd, to))
        return false;
    return ApplyRenameMaterial(c, cmd.line, from, to);
}

// $overridematerial <name> - point every loaded texture at one material. The
// entries are not merged, so an N-material model still writes N identical slots.
bool CmdOverrideMaterial(QcReader& c, const Token& cmd) {
    std::string to;
    if (!c.Want("a material name", cmd, to))
        return false;
    to = StripExtension(to);
    std::printf("$overridematerial is replacing ALL material references with %s.\n", to.c_str());
    for (auto& tex : c.in.mats.textures)
        tex.name = to;
    return true;
}

// $collapsematerial <from> <to> - faces that load with <from> take <to> instead,
// merging both into one material and mesh. Resolved at load time, so it must
// come before the $body/$model that loads <from>.
bool CmdCollapseMaterial(QcReader& c, const Token& cmd) {
    std::string from, to;
    if (!c.Want("a material name", cmd, from) ||
        !c.Want("a material to collapse to", cmd, to))
        return false;
    return ApplyCollapseMaterial(c, cmd.line, from, to);
}

// One $set body: `material <replaced> <replacement>` lines until '}'.
static bool ParseTextureSet(QcReader& c, const Token& cmd, std::vector<cm::CompileInput::SkinReplace>& fam) {
    if (!WantOpenBrace(c, cmd, "$texturegroup $set"))
        return false;

    while (true) {
        if (c.Eof())
            return c.Fail(cmd.line, "$texturegroup $set: missing '}'");
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "}")
            return true;
        if (t.quoted || _stricmp(t.text.c_str(), "material") != 0)
            return c.Fail(t.line, "$texturegroup $set: expected material or '}', got \"" +
                                  t.text + "\"");
        c.MarkOption();

        const Token sub{"$texturegroup $set material", t.line, false};
        // a brace is not a material name - Want would happily eat the '}' and
        // report the miscount somewhere else
        auto wantName = [&](const char* what, std::string& dst) {
            if (!c.AtCommand() && !c.Cur().quoted && (c.Cur().text == "}" || c.Cur().text == "{"))
                return c.Fail(t.line, sub.text + " expects " + what);
            return c.Want(what, sub, dst);
        };

        cm::CompileInput::SkinReplace r;
        if (!wantName("a material to replace", r.from) ||
            !wantName("a replacement material", r.to))
            return false;
        fam.push_back(std::move(r));
    }
}

// replacemodel <model> <rendermesh-or-file> - this LOD draws different geometry
static bool ParseReplaceModel(QcReader& c, const Token& cmd, cm::ScriptLod& lod) {
    cm::LodReplacement r;
    if (!c.Want("a model name", cmd, r.src) ||
        !c.Want("a replacement mesh", cmd, r.dst))
        return false;

    const bool flip = !c.Eof() && !c.Cur().quoted && Lower(c.Cur().text) == "reverse";
    if (flip) {
        c.pos++;
        c.MarkOption();
    }

    // "blank" means the LOD system was told to replace nothing - forget the entry entirely
    if (_stricmp(r.src.c_str(), "blank") == 0) {
        c.MarkOption(c.pos - (flip ? 3 : 2));
        return true;
    }

    r.srcSource = FindModelSource(c, r.src);
    if (!r.srcSource)
        return c.Fail(cmd.line, "replacemodel: unknown model \"" + r.src + "\"");

    auto it = c.rendermeshes.find(r.dst);
    if (flip && it != c.rendermeshes.end())
        return c.Fail(cmd.line, "replacemodel: reverse takes a source file; use $flipnormals on "
                                "$rendermesh \"" + r.dst + "\"");
    if (it != c.rendermeshes.end()) {
        r.source = it->second;
    } else {
        // a flipped mesh is a private load, so the same file stays usable unflipped
        MeshEdit edit;
        edit.name = r.dst;
        r.source = LoadSource(c, WithSourceExtension(c, r.dst), cmd.line, /*morphSource=*/true,
                              flip ? &edit : nullptr);
    }
    if (!r.source)
        return false;
    if (flip)
        source::FlipNormals(*r.source);

    lod.modelReplacements.push_back(std::move(r));
    return true;
}

// removemodel <model> - this LOD stops drawing the model entirely. Stored as a model replacement
// with no replacement geometry.
static bool ParseRemoveModel(QcReader& c, const Token& cmd, cm::ScriptLod& lod) {
    cm::LodReplacement r;
    if (!c.Want("a model name", cmd, r.src))
        return false;
    if (_stricmp(r.src.c_str(), "blank") == 0) {
        c.MarkOption(c.pos - 1);
        return true;
    }

    r.srcSource = FindModelSource(c, r.src);
    if (!r.srcSource)
        return c.Fail(cmd.line, "removemodel: unknown model \"" + r.src + "\"");

    lod.modelReplacements.push_back(std::move(r));
    return true;
}

// decimatemodel <model> <factor> - auto-generate this LOD from the full-detail
// mesh. factor is the share of triangles kept: 1.0 = all, 0.5 = half.
static bool ParseDecimateModel(QcReader& c, const Token& cmd, cm::ScriptLod& lod) {
    cm::LodReplacement r;
    if (!c.Want("a model name", cmd, r.src) ||
        !c.WantFloat("a decimation factor", cmd, r.decimation))
        return false;
    if (r.decimation <= 0.0f || r.decimation > 1.0f)
        return c.Fail(cmd.line, "decimatemodel: factor must be in (0, 1.0]");

    r.srcSource = FindModelSource(c, r.src);
    if (!r.srcSource)
        return c.Fail(cmd.line, "decimatemodel: unknown model \"" + r.src + "\"");

    lod.generateLods.push_back(std::move(r));
    return true;
}

bool CmdAllowRootLods(QcReader& c, const Token& cmd) {
    if (!c.WantInt("a root LOD count", cmd, c.in.allowRootLods))
        return false;
    if (c.in.allowRootLods < 0 || c.in.allowRootLods > 255)
        return c.Fail(cmd.line, "$allowrootlods must be 0-255");
    return true;
}

// $lod <switchvalue> { ... } / $shadowlod { ... }
//
// A shadow LOD reserves switch value -1, which is what identifies it to the
// engine, and has facial animation off by default.
bool CmdMinLod(QcReader& c, const Token& cmd) {
    if (!c.WantInt("a non-negative LOD index", cmd, c.in.minLod))
        return false;
    if (c.in.minLod < 0)
        return c.Fail(cmd.line, "$minlod must be non-negative");
    return true;
}

bool CmdLod(QcReader& c, const Token& cmd) {
    const bool isShadow = _stricmp(cmd.text.c_str(), "$shadowlod") == 0;

    for (const cm::ScriptLod& prev : c.in.scriptLods)
        if (prev.IsShadow())
            return c.Fail(cmd.line,
                          "$shadowlod must be the last LOD and there can be only one");

    cm::ScriptLod lod;
    if (isShadow) {
        lod.switchValue = -1.0f;
        lod.facialAnimation = false;
    } else {
        if (!c.WantFloat("a switch value", cmd, lod.switchValue))
            return false;
        if (lod.switchValue < 0.0f)
            return c.Fail(cmd.line, "$lod: negative switch values are reserved for $shadowlod");
    }

    // +1 for the implicit root LOD, which no $lod block writes
    if (c.in.scriptLods.size() + 2 > static_cast<size_t>(pulse::limits::kMaxNumLods))
        return c.Fail(cmd.line, "too many $lod blocks");

    if (!WantOpenBrace(c, cmd, cmd.text))
        return false;

    while (true) {
        if (c.Eof())
            return c.Fail(cmd.line, cmd.text + ": missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            break;

        const std::string opt = Lower(t.text);
        if (opt == "lodcmdlist") {
            std::string name;
            if (!c.Want("a $lodcmdlist name", t, name))
                return false;
            auto it = c.lodCmdlists.find(Lower(name));
            if (it == c.lodCmdlists.end())
                return c.Fail(t.line, "unknown lodcmdlist \"" + name + "\"");
            // parsed as if written inline; $lodcmdlist rejects nesting
            c.SpliceAt(c.pos, it->second);
        } else if (opt == "replacemodel") {
            if (!ParseReplaceModel(c, t, lod)) return false;
        } else if (opt == "removemodel") {
            if (!ParseRemoveModel(c, t, lod)) return false;
        } else if (opt == "decimatemodel") {
            if (!ParseDecimateModel(c, t, lod)) return false;
        } else if (opt == "decimateallmodel") {
            if (!c.WantFloat("a decimation factor", t, lod.decimateAllFactor))
                return false;
            if (lod.decimateAllFactor <= 0.0f || lod.decimateAllFactor > 1.0f)
                return c.Fail(t.line, "decimateallmodel: factor must be in (0, 1.0]");
        } else if (opt == "removesmallmeshes") {
            if (!c.WantFloat("a minimum unit size", t, lod.smallMeshLimit))
                return false;
            if (lod.smallMeshLimit <= 0.0f)
                return c.Fail(t.line, "removesmallmeshes: size must be positive");
            while (!c.Eof() && c.Cur().line == t.line &&
                   (c.Cur().quoted || c.Cur().text != "}")) {
                std::string name;
                if (!c.Want("a mesh name", t, name))
                    return false;
                source::Source* source = FindModelSource(c, name);
                if (!source)
                    return c.Fail(t.line, "removesmallmeshes: unknown mesh \"" + name + "\"");
                lod.smallMeshSources.push_back(source);
            }
        } else if (opt == "replacebone") {
            cm::LodReplacement r;
            if (!c.Want("a bone name", t, r.src) || !c.Want("a replacement bone", t, r.dst))
                return false;
            lod.boneReplacements.push_back(std::move(r));
        } else if (opt == "bonetreecollapse") {
            cm::LodReplacement r;
            if (!c.Want("a bone name", t, r.src))
                return false;
            lod.boneTreeCollapses.push_back(std::move(r));
        } else if (opt == "collapsejigglebones") {
            lod.collapseJiggleBones = true;
        } else if (opt == "collapseproceduralbones") {
            lod.collapseProceduralBones = true;
        } else if (opt == "replacematerial") {
            cm::LodReplacement r;
            if (!c.Want("a material name", t, r.src) ||
                !c.Want("a replacement material", t, r.dst))
                return false;
            // The replacement is named by string in the .vtx replacement list, never by material
            // id, so it does NOT join the material table. stock studiomdl registers it here and
            // then culls it right back out in CullUnusedMaterials - same result, one less step.
            lod.materialReplacements.push_back(std::move(r));
        } else if (opt == "replacematerialsubstring") {
            cm::LodReplacement r;
            if (!c.Want("a substring to match", t, r.src) ||
                !c.Want("a replacement material", t, r.dst))
                return false;
            if (r.src.empty())
                return c.Fail(t.line, "replacematerialsubstring: substring must not be empty");
            lod.materialSubstringReplacements.push_back(std::move(r));
        } else if (opt == "removemesh") {
            cm::LodReplacement r;
            if (!c.Want("a material name", t, r.src))
                return false;
            lod.meshRemovals.push_back(std::move(r));
        } else if (opt == "removemeshsubstring") {
            cm::LodReplacement r;
            if (!c.Want("a substring to match", t, r.src))
                return false;
            lod.meshSubstringRemovals.push_back(std::move(r));
        } else if (opt == "nomorphs" || opt == "nofacial") {
            lod.facialAnimation = false;
        } else if (opt == "facial") {
            lod.facialAnimation = !isShadow; // on is the plain-$lod default; a shadow forces it off
        } else if (opt == "use_skeletalaware_decimation") {
            lod.skeletalAwareDecimation = true;
        } else if (opt == "use_shadowlod_materials") {
            // silently ignored on a plain $lod, the way stock studiomdl does it - the flag is
            // model-wide and only means anything for the shadow LOD
            if (isShadow)
                lod.useShadowLodMaterials = true;
        } else {
            return c.Fail(t.line, cmd.text + ": unknown option \"" + t.text + "\"");
        }
    }

    return ApplyLod(c, cmd.line, std::move(lod));
}

// $lodcmdlist <name> { <$lod options> ... } - raw tokens `lodcmdlist <name>`
// splices into a $lod / $shadowlod block. Names match case-insensitively.
bool CmdLodCmdList(QcReader& c, const Token& cmd) {
    std::string name;
    if (!c.Want("a name", cmd, name))
        return false;
    const std::string key = Lower(name);
    if (c.lodCmdlists.count(key))
        return c.Fail(cmd.line, "duplicate $lodcmdlist \"" + name + "\"");
    if (!WantOpenBrace(c, cmd, cmd.text))
        return false;

    std::vector<Token> body;
    const bool savedRaw = c.rawCollect;
    c.rawCollect = true;
    for (;;) {
        if (c.Eof()) {
            c.rawCollect = savedRaw;
            return c.Fail(cmd.line, "$lodcmdlist \"" + name + "\" is missing '}'");
        }
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "}")
            break;
        if (!t.quoted && _stricmp(t.text.c_str(), "lodcmdlist") == 0) {
            c.rawCollect = savedRaw;
            return c.Fail(t.line, "$lodcmdlist \"" + name + "\" cannot nest a lodcmdlist");
        }
        body.push_back(t);
    }
    c.rawCollect = savedRaw;
    c.lodCmdlists[key] = std::move(body);
    return true;
}

// $texturegroup [name] accepts positional material rows or explicit $set blocks.
// Legacy row 0 defines columns; later rows and each $set append skin families.
// Family 0 uses the model's own materials, shared across all groups.
bool CmdTextureGroup(QcReader& c, const Token& cmd) {
    if (!c.AtCommand() && (c.Cur().quoted || c.Cur().text != "{")) {
        std::string name;
        if (!c.Want("a group name", cmd, name))
            return false;
    }
    if (!WantOpenBrace(c, cmd, cmd.text))
        return false;

    c.in.keepUnusedSkinMaterials = true;
    const bool legacy = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    std::vector<std::string> base;
    bool haveBase = false;
    while (true) {
        if (c.Eof())
            return c.Fail(cmd.line, "$texturegroup: missing '}'");
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "}")
            break;
        if (legacy) {
            if (t.quoted || t.text != "{")
                return c.Fail(t.line, "$texturegroup: expected a material row or '}'");
            std::vector<std::string> row;
            while (true) {
                if (c.Eof())
                    return c.Fail(t.line, "$texturegroup: material row is missing '}'");
                if (!c.Cur().quoted && c.Cur().text == "}") {
                    ++c.pos;
                    break;
                }
                if (c.AtCommand() || (!c.Cur().quoted && c.Cur().text == "{"))
                    return c.Fail(c.Cur().line, "$texturegroup: expected a material name or '}'");
                row.push_back(c.toks[c.pos++].text);
            }
            if (!haveBase) {
                base = std::move(row);
                haveBase = true;
                continue;
            }
            if (row.size() != base.size())
                return c.Fail(t.line, "$texturegroup: every material row must have " +
                                      std::to_string(base.size()) + " entries");
            std::vector<cm::CompileInput::SkinReplace> fam;
            for (size_t i = 0; i < base.size(); ++i)
                if (row[i] != base[i])
                    fam.push_back({base[i], row[i]});
            c.in.skinFamilies.push_back(std::move(fam));
            continue;
        }
        if (t.quoted || _stricmp(t.text.c_str(), "$set") != 0)
            return c.Fail(t.line, "$texturegroup: expected $set or '}', got \"" +
                                  t.text + "\"");

        std::vector<cm::CompileInput::SkinReplace> fam;
        if (!ParseTextureSet(c, t, fam))
            return false;
        c.in.skinFamilies.push_back(std::move(fam));
    }

    // Include the base family in the limit.
    if (c.in.skinFamilies.size() + 1 > static_cast<size_t>(pulse::limits::kMaxSkinFamilies))
        return c.Fail(cmd.line, "too many $texturegroup skin families");
    return true;
}

// $meshsortorder { <material> ... } - draw order for the meshes of every
// submodel, and for the $modelgroups holding them. The engine never sorts
// meshes, so this is the only handle on which translucent surface lands on top.
bool CmdMeshSortOrder(QcReader& c, const Token& cmd) {
    if (!WantOpenBrace(c, cmd, cmd.text))
        return false;

    while (true) {
        if (c.Eof())
            return c.Fail(cmd.line, "$meshsortorder: missing '}'");
        const Token t = c.toks[c.pos++];
        if (!t.quoted && t.text == "}")
            break;
        c.in.meshSortOrder.push_back(StripExtension(t.text));
    }
    return true;
}

} // namespace pulse::loader::detail
