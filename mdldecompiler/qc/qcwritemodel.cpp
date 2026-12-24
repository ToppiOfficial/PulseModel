// qcwritemodel.cpp - the header settings, materials, skins, body groups, includes and key values of the .qc.

#include "qc/qcwriter.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "read/mdlread.h"

namespace mdldecompiler {

// The running contents word starts at CONTENTS_SOLID and each token only adds
// or removes bits, so "notsolid" carries any value that lacks solid. Only the
// pure-add words are named; grate (which also clears solid) and anything
// unrecognized go out as one hex token, which ORs in the same way.
static std::string ContentsTokens(int32_t v) {
    static const struct {
        int32_t bit;
        const char* name;
    } kNamed[] = {{fm::CONTENTS_SOLID, "solid"},
                  {fm::CONTENTS_LADDER, "ladder"},
                  {fm::CONTENTS_MONSTER, "monster"},
                  {fm::CONTENTS_DEBRIS, "debris"}};

    std::string out;
    int32_t rest = v;
    for (const auto& k : kNamed)
        if (v & k.bit) {
            out += (out.empty() ? "" : " ") + std::string(k.name);
            rest &= ~k.bit;
        }
    if (rest) {
        char hex[16];
        std::snprintf(hex, sizeof hex, "0x%X", static_cast<unsigned>(rest));
        out += (out.empty() ? "" : " ") + std::string(hex);
    }
    if (!(v & fm::CONTENTS_SOLID))
        out += (out.empty() ? "" : " ") + std::string("notsolid");
    return out.empty() ? "notsolid" : out;
}

void WriteHeader(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    q.Line("$modelname \"" + std::string(h.name) + "\"");
    if (ModelUsesUpAxisY(m))
        q.Line("$upaxis Y");

    // sources go in meshes/ and anims/ beside the script - registered here so
    // every reference below can name a bare filename
    q.Blank();
    if (!g_studiomdl) {
        q.Line("$addsearchdir \"meshes\"");
        q.Line("$addsearchdir \"anims\"");
        q.Blank();
    }

    // stock only spells the static archetype - general and simple have no command
    if (!g_studiomdl)
        q.Line(std::string("$modelarchetype ") + Archetype(m));
    else if (std::strcmp(Archetype(m), "static") == 0)
        q.Line("$staticprop");

    const char* prop = m.Str(m.buf.data(), h.surfacepropindex);
    if (*prop)
        q.Line("$surfaceprop \"" + std::string(prop) + "\"");

    q.Line("$contents " + ContentsTokens(h.contents));

    if (h.flags & fm::STUDIOHDR_FLAGS_FORCE_OPAQUE)
        q.Line(g_studiomdl ? "$opaque" : "$renderpass opaque");
    else if (h.flags & fm::STUDIOHDR_FLAGS_TRANSLUCENT_TWOPASS)
        q.Line(g_studiomdl ? "$mostlyopaque" : "$renderpass mostlyopaque");

    if (h.flags & fm::STUDIOHDR_FLAGS_AMBIENT_BOOST)
        q.Line("$ambientboost");
    if (h.flags & fm::STUDIOHDR_FLAGS_DO_NOT_CAST_SHADOWS)
        q.Line("$donotcastshadows");
    if (h.flags & fm::STUDIOHDR_FLAGS_FORCE_PHONEME_CROSSFADE)
        q.Line("$forcephonemecrossfade");
    if (h.flags & fm::STUDIOHDR_FLAGS_NO_FORCED_FADE)
        q.Line("$noforcedfade");
    if (h.flags & fm::STUDIOHDR_FLAGS_CAST_TEXTURE_SHADOWS)
        q.Line("$casttextureshadows");
    if (h.flags & fm::STUDIOHDR_FLAGS_CONSTANT_DIRECTIONAL_LIGHT_DOT)
        q.Line("$constantdirectionallight " + F(h.constdirectionallightdot / 255.0f));
    if (h.numAllowedRootLODs)
        q.Line("$allowrootlods " + std::to_string(h.numAllowedRootLODs));

    q.Blank();
    q.Line("$bbox " + V3(h.hull_min) + "  " + V3(h.hull_max));
    if (h.view_bbmin.x || h.view_bbmin.y || h.view_bbmin.z || h.view_bbmax.x || h.view_bbmax.y ||
        h.view_bbmax.z)
        q.Line("$cbox " + V3(h.view_bbmin) + "  " + V3(h.view_bbmax));
    if (h.eyeposition.x || h.eyeposition.y || h.eyeposition.z)
        q.Line("$eyeposition " + V3(Unswizzle(h.eyeposition)));

    const fm::studiohdr2_t* h2 = m.At<fm::studiohdr2_t>(m.buf.data(), h.studiohdr2index);
    const int illumAtt = IllumAttachment(m);
    if (illumAtt < 0) {
        q.Line("$illumposition " + V3(Unswizzle(h.illumposition)));
    } else {
        // the bone form lives in the attachment, not in the header numbers
        const fm::mstudioattachment_t& a = m.At<fm::mstudioattachment_t>(
            m.buf.data(), h.localattachmentindex, h.numlocalattachments)[illumAtt];
        pm::RadianEuler rot;
        pm::Vector3 pos;
        pm::MatrixAngles(pm::ConcatTransforms(StaticPropUnturn(m), a.local), rot, pos);
        const std::vector<std::string> names = BoneNames(m);
        const std::string bone =
            (a.localbone >= 0 && static_cast<size_t>(a.localbone) < names.size())
                ? names[a.localbone]
                : std::string();
        q.Line("$illumposition " + V3(pos) + " \"" + bone + "\"");
    }
    if (h2 && h2->flMaxEyeDeflection != 0.0f)
        q.Line("$maxeyedeflection " + Deg(std::acos(h2->flMaxEyeDeflection)));
}

// $cdmaterials. An empty entry is skipped: the compiler adds one of its own the
// moment any texture is relative-path flagged, which every DMX texture is, so
// re-declaring it would leave the model with two. A model whose material path
// lives in the texture names rather than here is exactly that case.
void WriteMaterials(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const int32_t* cds = m.At<int32_t>(m.buf.data(), h.cdtextureindex, h.numcdtextures);
    if (!cds)
        return;
    bool any = false;
    for (int i = 0; i < h.numcdtextures; ++i) {
        std::string cd = m.Str(m.buf.data(), cds[i]);
        if (cd.empty())
            continue;
        std::replace(cd.begin(), cd.end(), '/', '\\'); // Source path convention
        if (!any) {
            q.Blank();
            any = true;
        }
        q.Line("$cdmaterials \"" + cd + "\"");
    }
}

// Console list of the materials the model references. No .vmt is extracted -
// this is the checklist of what has to be supplied by hand for a recompile.
void PrintMaterials(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const std::vector<std::string> names = TextureNames(m);
    if (names.empty())
        return;
    std::printf("\nmaterials:\n");
    for (const std::string& n : names)
        std::printf("  %s.vmt\n", n.c_str());
    const int32_t* cds = m.At<int32_t>(m.buf.data(), h.cdtextureindex, h.numcdtextures);
    for (int i = 0; cds && i < h.numcdtextures; ++i) {
        const std::string cd = m.Str(m.buf.data(), cds[i]);
        if (!cd.empty())
            std::printf("  searched in \"%s\"\n", cd.c_str());
    }
}

// $texturegroup - one $set per skin family past family 0, listing only the
// slots that actually differ from it.
void WriteSkins(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    if (h.numskinfamilies <= 1 || h.numskinref <= 0)
        return;
    const int16_t* skins =
        m.At<int16_t>(m.buf.data(), h.skinindex, h.numskinfamilies * h.numskinref);
    if (!skins)
        return;
    const std::vector<std::string> names = TextureNames(m);
    auto name = [&](int16_t i) {
        return (i >= 0 && static_cast<size_t>(i) < names.size()) ? BaseName(names[i])
                                                                 : std::string();
    };

    // stock's form is one braced row per family including the base one, and only
    // the slots that vary - a column identical down every row is an untouched
    // material that the group must not claim.
    if (g_studiomdl) {
        std::vector<int> cols;
        for (int r = 0; r < h.numskinref; ++r)
            for (int fam = 1; fam < h.numskinfamilies; ++fam)
                if (skins[fam * h.numskinref + r] != skins[r]) {
                    cols.push_back(r);
                    break;
                }
        if (cols.empty())
            return;
        q.Blank();
        q.Line("$texturegroup \"skinfamilies\"");
        q.Line("{");
        for (int fam = 0; fam < h.numskinfamilies; ++fam) {
            std::string row = "    {";
            for (int r : cols)
                row += " \"" + name(skins[fam * h.numskinref + r]) + "\"";
            q.Line(row + " }");
        }
        q.Line("}");
        return;
    }

    q.Blank();
    q.Line("$texturegroup {");
    for (int fam = 1; fam < h.numskinfamilies; ++fam) {
        q.Line("    $set {");
        for (int r = 0; r < h.numskinref; ++r) {
            const int16_t base = skins[r], cur = skins[fam * h.numskinref + r];
            if (base != cur)
                q.Line("        material \"" + name(base) + "\" \"" + name(cur) + "\"");
        }
        q.Line("    }");
    }
    q.Line("}");
}

// $rendermesh + $modelgroup, or in -studiomdl mode $bodygroup / $model.
// `faceBody` is the captured flex/eye markup, which only a $model can hold.
void WriteBodyParts(Qc& q, const Mdl& m, const std::vector<std::vector<std::string>>& meshNames,
                    const std::string& faceBody) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    if (!parts || meshNames.empty())
        return;

    // studiomdl has no $rendermesh - a $bodygroup/$model names the file itself
    if (!g_studiomdl) {
        q.Blank();
        for (const std::vector<std::string>& part : meshNames)
            for (const std::string& name : part)
                if (!name.empty())
                    q.Line("$rendermesh \"" + name + "\" \"" + MeshFile(name) + "\"");
    }

    // the markup has to land on some $model even when no mesh admits to
    // carrying a morph - bodypart 0 is the only sane fallback
    int facePart = FacePart(m);
    if (facePart < 0 && !faceBody.empty())
        facePart = 0;

    bool placed = false;
    for (int i = 0; i < h.numbodyparts; ++i) {
        const std::string part = m.Str(&parts[i], parts[i].sznameindex);
        q.Blank();
        if (!g_studiomdl) {
            q.Line("$modelgroup \"" + part + "\" {");
            for (const std::string& name : meshNames[i])
                // stock studiomdl is quoted too - a model name with a space in it is one token only
                // when it is
                q.Line(name.empty() ? "    blank"
                                    : "    mesh name \"" + name + "\" \"" + name + "\"");
            q.Line("}");
            continue;
        }

        // A $bodygroup entry takes no options, so a model with flex/eyeball data
        // has to be a $model - which makes its own single-model bodypart. Only a
        // part with something to choose between loses anything that way, so only
        // that one gets the grouping written out commented.
        const bool split = i == facePart;
        const char* pre = split ? "// " : "";
        if (!split || meshNames[i].size() > 1) {
            if (split)
                q.Line("// flex/eyeball data forces $model, which cannot be a bodygroup member:");
            q.Line(pre + ("$bodygroup \"" + part + "\""));
            q.Line(std::string(pre) + "{");
            for (const std::string& name : meshNames[i])
                q.Line(pre +
                       (name.empty() ? "    blank" : "    studio \"" + MeshFile(name) + "\""));
            q.Line(std::string(pre) + "}");
        }
        if (!split)
            continue;
        for (const std::string& name : meshNames[i]) {
            if (name.empty())
                continue;
            // $model reads its options off the command's own line, so a '{' on
            // the next one never opens the block - the file becomes an option
            const bool body = !placed && !faceBody.empty();
            q.Line("$model \"" + name + "\" \"" + MeshFile(name) + "\"" + (body ? " {" : ""));
            if (!body)
                continue;
            Indent(q, faceBody, "    ");
            q.Line("}");
            placed = true;
        }
    }
}

// $includemodel. The loader prefixes "models/" on the way in, so it comes back
// off - re-adding it would compile to "models/models/...".
void WriteIncludeModels(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiomodelgroup_t* g =
        m.At<fm::mstudiomodelgroup_t>(m.buf.data(), h.includemodelindex, h.numincludemodels);
    if (!g || h.numincludemodels <= 0)
        return;
    q.Blank();
    for (int i = 0; i < h.numincludemodels; ++i) {
        std::string n = m.Str(&g[i], g[i].sznameindex);
        std::string lower = n.substr(0, 7);
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (lower == "models/")
            n.erase(0, 7);
        q.Line("$includemodel \"" + n + "\"");
    }
}

// Re-indent a keyvalues1 blob: one pair per line, `key {` opening a block.
// Quoting is preserved as authored; a `//` comment runs to end of line.
void EmitKeyValues(Qc& q, const std::string& text, std::string indent,
                   bool normalizeModelPaths) {
    struct Tok { std::string s; bool quoted; };
    std::vector<Tok> t;
    for (size_t p = 0; p < text.size();) {
        const char c = text[p];
        if (std::isspace(static_cast<unsigned char>(c))) { ++p; continue; }
        if (c == '/' && p + 1 < text.size() && text[p + 1] == '/') {
            p = text.find('\n', p);
            if (p == std::string::npos) break;
            continue;
        }
        if (c == '"') {
            const size_t e = text.find('"', p + 1);
            if (e == std::string::npos) break;
            t.push_back({text.substr(p + 1, e - p - 1), true});
            p = e + 1;
        } else if (c == '{' || c == '}') {
            t.push_back({std::string(1, c), false});
            ++p;
        } else {
            const size_t e = text.find_first_of(" \t\r\n{}\"", p);
            t.push_back({text.substr(p, e - p), false});
            p = e == std::string::npos ? text.size() : e;
        }
    }

    auto spell = [](const Tok& k) { return k.quoted ? "\"" + k.s + "\"" : k.s; };
    for (size_t i = 0; i < t.size(); ++i) {
        if (t[i].s == "}" && !t[i].quoted) {
            if (indent.size() >= 4)
                indent.resize(indent.size() - 4);
            q.Line(indent + "}");
        } else if (i + 1 < t.size() && t[i + 1].s == "{" && !t[i + 1].quoted) {
            q.Line(indent + spell(t[i]) + " {");
            indent += "    ";
            ++i;
        } else if (i + 1 < t.size()) {
            Tok value = t[i + 1];
            const bool modelKey = t[i].s.size() == 5 &&
                std::equal(t[i].s.begin(), t[i].s.end(), "model",
                           [](char a, char b) {
                               return std::tolower(static_cast<unsigned char>(a)) == b;
                           });
            if (normalizeModelPaths && modelKey)
                std::replace(value.s.begin(), value.s.end(), '\\', '/');
            q.Line(indent + spell(t[i]) + " " + spell(value));
            ++i;
        } else {
            q.Line(indent + spell(t[i]));
        }
    }
}

// $keyvalues
void WriteKeyValues(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const char* kv = m.At<char>(m.buf.data(), h.keyvalueindex, h.keyvaluesize);
    if (!kv || h.keyvaluesize <= 0)
        return;

    const std::string text = KeyValuesBody(std::string(kv, strnlen(kv, h.keyvaluesize)));
    if (text.empty())
        return;

    q.Blank();
    q.Line("$keyvalues {");
    EmitKeyValues(q, text, "    ");
    q.Line("}");
}

} // namespace mdldecompiler
