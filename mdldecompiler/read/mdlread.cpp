// mdlread.cpp - see mdlread.h.

#include "read/mdlread.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "format/phy.h"
#include "pathcompat.h"

namespace mdldecompiler {

std::string AbsolutePath(const std::string& path) {
    return pulse::Utf8(std::filesystem::absolute(std::filesystem::path(path)).lexically_normal());
}

bool ReadFile(const char* path, Mdl& m, int forceVersion, std::string& err) {
    std::FILE* f = std::fopen(path, "rb");
    if (!f) {
        err = std::string("cannot open \"") + path + "\"";
        return false;
    }
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (size < static_cast<long>(sizeof(fm::studiohdr_t))) {
        err = std::string("\"") + path + "\" is too small to be a .mdl";
        std::fclose(f);
        return false;
    }
    m.buf.resize(static_cast<size_t>(size));
    const size_t got = std::fread(m.buf.data(), 1, m.buf.size(), f);
    std::fclose(f);
    if (got != m.buf.size()) {
        err = std::string("short read on \"") + path + "\"";
        return false;
    }

    m.hdr = reinterpret_cast<const fm::studiohdr_t*>(m.buf.data());
    if (m.hdr->id != fm::kIdStudioHeader) {
        err = std::string("\"") + path + "\" is not a studio model (bad id)";
        return false;
    }
    const int32_t headerVersion = m.hdr->version;
    const int32_t version = forceVersion ? forceVersion : headerVersion;
    if (version != headerVersion)
        std::printf("file says version %d, reading it as %d\n", headerVersion, version);
    // 44 through 49 share one binary layout: Valve only ever repurposed reserved
    // padding in studiohdr_t/mstudiobone_t/mstudioanimdesc_t/mstudioseqdesc_t,
    // never moved a field, so the v49 structs below read them all. studiohdr2_t
    // only exists from 45 on; earlier files simply have studiohdr2index == 0,
    // which every reader here already treats as "no extension header".
    if (version < 44 || version > 49)
        std::printf("model version %d is outside the confirmed 44-49 range; reading it as 49 anyway\n",
                     version);
    return true;
}

// Which archetype the compile ran under. Static sets the flag and collapses to
// one "static_prop" bone; simple collapses to one "prop_root"; general keeps
// the skeleton. A surviving bone table is therefore the whole signal.
const char* Archetype(const Mdl& m) {
    if (m.hdr->flags & fm::STUDIOHDR_FLAGS_STATIC_PROP)
        return "static";
    return m.hdr->numbones <= 1 ? "simple" : "general";
}

// $illumposition with a bone becomes a rigid "__illumPosition" attachment the
// header points at; returns that attachment's index, or -1 when it is static.
int IllumAttachment(const Mdl& m) {
    const fm::studiohdr2_t* h2 =
        m.At<fm::studiohdr2_t>(m.buf.data(), m.hdr->studiohdr2index);
    if (!h2 || h2->illumpositionattachmentindex <= 0 ||
        h2->illumpositionattachmentindex > m.hdr->numlocalattachments)
        return -1;
    return h2->illumpositionattachmentindex - 1;
}

bool ModelHasFlexes(const Mdl& m, const fm::mstudiomodel_t& mo) {
    const fm::mstudiomesh_t* meshes = m.At<fm::mstudiomesh_t>(&mo, mo.meshindex, mo.nummeshes);
    for (int k = 0; meshes && k < mo.nummeshes; ++k)
        if (meshes[k].numflexes > 0)
            return true;
    return false;
}

// Does this model carry morph or eyeball data - i.e. must it be a $model?
static bool ModelHasFace(const Mdl& m, const fm::mstudiomodel_t& mo) {
    return mo.numeyeballs > 0 || ModelHasFlexes(m, mo);
}

// The alias each model's .dmx is written under, "" for a blank body. dmxwrite
// writes <alias>.dmx and every reference in the script names it.
std::vector<std::vector<std::string>> MeshNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::vector<std::string>> out;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    if (!parts)
        return out;
    std::set<std::string> used;
    out.resize(h.numbodyparts);
    for (int i = 0; i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j) {
            if (models[j].numvertices == 0) {
                out[i].push_back(""); // blank body
                continue;
            }
            const std::string file(models[j].name, strnlen(models[j].name, sizeof models[j].name));
            std::string name = StripExt(BaseName(file));
            if (!CleanName(name))
                name = "mesh";
            std::string unique = name;
            for (int n = 2; !used.insert(unique).second; ++n)
                unique = name + "_" + std::to_string(n);
            out[i].push_back(unique);
        }
    }
    return out;
}

// The bodypart carrying the morph/eyeball data - in studiomdl mode the one that
// has to be a $model. -1 when nothing does.
int FacePart(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    for (int i = 0; parts && i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j)
            if (ModelHasFace(m, models[j]))
                return i;
    }
    return -1;
}

// Skips the header and the per-solid collision blobs, then reads the text that
// follows up to its NUL. Missing or malformed file = no sections, no output.
std::vector<PhySection> ReadPhy(const std::string& mdlPath) {
    std::vector<PhySection> out;
    std::FILE* f = std::fopen((StripExt(mdlPath) + ".phy").c_str(), "rb");
    if (!f)
        return out;
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    std::vector<char> buf(size > 0 ? static_cast<size_t>(size) : 0);
    const size_t got = buf.empty() ? 0 : std::fread(buf.data(), 1, buf.size(), f);
    std::fclose(f);
    if (got != buf.size() || buf.size() < sizeof(fm::phyheader_t))
        return out;

    const fm::phyheader_t* h = reinterpret_cast<const fm::phyheader_t*>(buf.data());
    size_t p = sizeof(fm::phyheader_t);
    for (int i = 0; i < h->solidCount; ++i) {
        int32_t blob = 0;
        if (p + sizeof(blob) > buf.size())
            return out;
        std::memcpy(&blob, &buf[p], sizeof(blob));
        p += sizeof(blob);
        if (blob < 0 || p + static_cast<size_t>(blob) > buf.size())
            return out;
        p += static_cast<size_t>(blob);
    }

    struct PhyToken {
        std::string text;
        size_t begin = 0;
        size_t end = 0;
    };
    std::vector<PhyToken> toks;
    while (p < buf.size() && buf[p]) {
        const size_t begin = p;
        const char c = buf[p];
        if (std::isspace(static_cast<unsigned char>(c))) {
            ++p;
        } else if (c == '"') {
            size_t e = p + 1;
            while (e < buf.size() && buf[e] && buf[e] != '"')
                ++e;
            if (e >= buf.size() || !buf[e])
                return out;
            p = e + 1;
            toks.push_back({std::string(&buf[begin + 1], e - begin - 1), begin, p});
        } else if (c == '{' || c == '}') {
            ++p;
            toks.push_back({std::string(1, c), begin, p});
        } else {
            size_t e = p;
            while (e < buf.size() && buf[e] && !std::isspace(static_cast<unsigned char>(buf[e])) &&
                   buf[e] != '{' && buf[e] != '}')
                ++e;
            p = e;
            toks.push_back({std::string(&buf[begin], e - begin), begin, p});
        }
    }

    for (size_t i = 0; i + 1 < toks.size();) {
        if (toks[i + 1].text != "{") {
            ++i;
            continue;
        }
        PhySection s;
        s.name = toks[i].text;
        const size_t first = i;
        size_t cursor = i + 2;
        int depth = 1;
        while (cursor < toks.size() && depth > 0) {
            if (toks[cursor].text == "{") {
                depth++;
                cursor++;
            } else if (toks[cursor].text == "}") {
                depth--;
                cursor++;
            } else if (depth == 1 && cursor + 1 < toks.size() &&
                       toks[cursor + 1].text != "{" && toks[cursor + 1].text != "}") {
                s.kv.emplace_back(toks[cursor].text, toks[cursor + 1].text);
                cursor += 2;
            } else {
                cursor++;
            }
        }
        if (depth != 0)
            return out;
        s.raw.assign(&buf[toks[first].begin], toks[cursor - 1].end - toks[first].begin);
        out.push_back(std::move(s));
        i = cursor;
    }
    return out;
}

std::vector<std::string> PoseParamNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::string> names;
    const fm::mstudioposeparamdesc_t* p = m.At<fm::mstudioposeparamdesc_t>(
        m.buf.data(), h.localposeparamindex, h.numlocalposeparameters);
    for (int i = 0; p && i < h.numlocalposeparameters; ++i)
        names.push_back(m.Str(&p[i], p[i].sznameindex));
    return names;
}

// transition graph nodes. The name offsets are relative to the file start, and
// a sequence's entry/exit node is 1-based.
std::vector<std::string> NodeNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::string> names;
    const int32_t* off = m.At<int32_t>(m.buf.data(), h.localnodenameindex, h.numlocalnodes);
    for (int i = 0; off && i < h.numlocalnodes; ++i)
        names.push_back(m.Str(m.buf.data(), off[i]));
    return names;
}

// SetupEyeballs clones one authored $eyeball onto every model whose mesh
// carries the eye material, so the same eyeball reappears once per body. With
// no name to key on, identical bone+org+radius means it is the same one.
std::vector<EyeballRef> GatherEyeballs(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const std::vector<std::string> texNames = TextureNames(m);
    std::vector<EyeballRef> eyes;
    std::set<std::string> seen;

    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    for (int i = 0; parts && i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j) {
            const fm::mstudioeyeball_t* eb = m.At<fm::mstudioeyeball_t>(
                &models[j], models[j].eyeballindex, models[j].numeyeballs);
            const fm::mstudiomesh_t* meshes =
                m.At<fm::mstudiomesh_t>(&models[j], models[j].meshindex, models[j].nummeshes);
            for (int k = 0; eb && k < models[j].numeyeballs; ++k) {
                const std::string key = std::to_string(eb[k].bone) + "|" + V3(eb[k].org) + "|" +
                                        F(eb[k].radius);
                if (!seen.insert(key).second)
                    continue;
                EyeballRef ref{&eb[k], std::string(), std::string(), {}};
                // the owning mesh is the one WriteModel tagged as a custom
                // (eyeball) material, keyed by this eyeball's ordinal
                for (int n = 0; meshes && n < models[j].nummeshes; ++n)
                    if (meshes[n].materialtype == 1 && meshes[n].materialparam == k &&
                        meshes[n].material >= 0 &&
                        static_cast<size_t>(meshes[n].material) < texNames.size()) {
                        ref.material = texNames[meshes[n].material];
                        break;
                    }
                eyes.push_back(ref);
            }
        }
    }
    return eyes;
}

// Which flexdescs already exist by the time the rules are read - only the ones
// a morph's vertex data brings in, which land when the mesh is loaded. The
// $eyeball/$eyelid/$mouth descs are created later, so a rule naming one still
// needs a $flexlocalvar ahead of it or it resolves against nothing.
std::vector<bool> DescHasGeometry(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<bool> used(h.numflexdesc > 0 ? h.numflexdesc : 0, false);
    auto mark = [&](int d) {
        if (d >= 0 && d < h.numflexdesc)
            used[d] = true;
    };

    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    for (int i = 0; parts && i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j) {
            const fm::mstudiomesh_t* meshes =
                m.At<fm::mstudiomesh_t>(&models[j], models[j].meshindex, models[j].nummeshes);
            for (int k = 0; meshes && k < models[j].nummeshes; ++k) {
                const fm::mstudioflex_t* fx =
                    m.At<fm::mstudioflex_t>(&meshes[k], meshes[k].flexindex, meshes[k].numflexes);
                for (int n = 0; fx && n < meshes[k].numflexes; ++n) {
                    mark(fx[n].flexdesc);
                    if (fx[n].flexpair > 0)
                        mark(fx[n].flexpair);
                }
            }
        }
    }
    return used;
}

// The contents of a stored keyvalues block, without the outer "mdlkeyvalue { }"
// that a compiler puts back on write.
std::string KeyValuesBody(std::string text) {
    const size_t open = text.find('{'), close = text.rfind('}');
    if (text.compare(0, 11, "mdlkeyvalue") == 0 && open != std::string::npos &&
        close != std::string::npos && close > open)
        text = text.substr(open + 1, close - open - 1);

    const size_t first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos)
        return {};
    return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

// Distinct arrays in first-use order. A $declaresequence slot has no animation
// behind it, so its all-zero array is not an authored list; an all-ones array is
// the untouched default and needs no command. Each list is named after the first
// sequence that uses it, the convention other decompilers settled on - the
// authored name itself is not in the file.
WeightLists GatherWeightLists(const Mdl& m) {
    WeightLists out;
    const fm::studiohdr_t& h = *m.hdr;
    out.animLists.resize(static_cast<size_t>(std::max(h.numlocalanim, 0)));
    const fm::mstudioseqdesc_t* seqs =
        m.At<fm::mstudioseqdesc_t>(m.buf.data(), h.localseqindex, h.numlocalseq);
    if (!seqs || std::strcmp(Archetype(m), "general") != 0)
        return out;

    for (int i = 0; i < h.numlocalseq; ++i) {
        if (seqs[i].flags & fm::STUDIO_OVERRIDE)
            continue;
        const float* w = m.At<float>(&seqs[i], seqs[i].weightlistindex, h.numbones);
        if (!w)
            continue;
        std::vector<float> v(w, w + h.numbones);
        if (std::all_of(v.begin(), v.end(), [](float f) { return f == 1.0f; })) {
            out.sawPlain = true;
            continue;
        }
        if (!out.NameFor(v).empty())
            continue;
        const std::string label = m.Str(&seqs[i], seqs[i].szlabelindex);
        std::string name =
            "weights_" + (CleanName(label) ? label : std::to_string(out.lists.size()));
        // two sequences can share a name but keep different weights - .mdl stores
        // values, not the authored list name, so uniquify or recompile duplicates.
        std::string base = name;
        for (int n = 2; out.HasName(name); ++n)
            name = base + "_" + std::to_string(n);
        out.lists.emplace_back(std::move(name), std::move(v));
    }

    // A sequence stores the highest weight of its animations, so an animation's own weights are the
    // lowest of the sequences that play it.
    if (out.DefaultApplies())
        return out;
    std::vector<std::vector<float>> animWeights(out.animLists.size());
    for (int i = 0; i < h.numlocalseq; ++i) {
        const int count = std::max(seqs[i].groupsize[0], 1) * std::max(seqs[i].groupsize[1], 1);
        const int16_t* grid = m.At<int16_t>(&seqs[i], seqs[i].animindexindex, count);
        const float* w = m.At<float>(&seqs[i], seqs[i].weightlistindex, h.numbones);
        if ((seqs[i].flags & fm::STUDIO_OVERRIDE) || !grid || !w)
            continue;

        for (int k = 0; k < count; ++k) {
            if (grid[k] < 0 || grid[k] >= h.numlocalanim)
                continue;
            std::vector<float>& own = animWeights[grid[k]];
            if (own.empty())
                own.assign(w, w + h.numbones);
            for (int b = 0; b < h.numbones; ++b)
                own[b] = std::min(own[b], w[b]);
        }
    }
    for (size_t i = 0; i < animWeights.size(); ++i) {
        std::vector<float>& own = animWeights[i];
        if (std::all_of(own.begin(), own.end(), [](float f) { return f == 1.0f; }))
            continue;

        out.animLists[i] = out.NameFor(own);
        if (!out.animLists[i].empty())
            continue;
        std::string name = "weights_anim_" + std::to_string(i);
        while (out.HasName(name))
            name += "_";
        out.animLists[i] = name;
        out.lists.emplace_back(std::move(name), std::move(own));
    }
    return out;
}
BlockUse AnimBlockUse(const Mdl& m, const fm::mstudioanimdesc_t& a) {
    BlockUse u;
    const int frames = a.numframes > 0 ? a.numframes : 1;
    const int n = a.sectionframes > 0 ? frames / a.sectionframes + 2 : 0;
    const fm::mstudioanimsections_t* s =
        n ? m.At<fm::mstudioanimsections_t>(&a, a.sectionindex, n) : nullptr;
    if (!s) {
        u.external = a.animblock > 0;
        return u;
    }
    for (int i = 0; i < n; ++i) {
        if (s[i].animblock > 0) {
            u.external = true;
            break;
        }
        ++u.localSections;
    }
    return u;
}

// `highres` stores positions as full floats, and the only record of it is the
// per-bone flag byte array of a frame-anim section - which usually sits in the
// .ani, so that file is read too. Undetectable if the .ani is missing.
bool AnimBlockHighRes(const Mdl& m, const fm::mstudioanimdesc_t* a, int count, int numbones,
                      const fm::mstudioanimblock_t* blocks, int numblocks,
                      const std::vector<char>& ani) {
    for (int i = 0; i < count; ++i) {
        if (!(a[i].flags & fm::STUDIO_FRAMEANIM) || (a[i].flags & fm::STUDIO_ALLZEROS))
            continue;
        int32_t block = a[i].animblock, off = a[i].animindex;
        if (a[i].sectionframes > 0) {
            const fm::mstudioanimsections_t* s =
                m.At<fm::mstudioanimsections_t>(&a[i], a[i].sectionindex, 1);
            if (!s)
                continue;
            block = s->animblock;
            off = s->animindex;
        }
        const uint8_t* flags = nullptr;
        if (block == 0) {
            const fm::mstudio_frame_anim_t* fa = m.At<fm::mstudio_frame_anim_t>(&a[i], off);
            flags = fa ? m.At<uint8_t>(fa, static_cast<int32_t>(sizeof(*fa)), numbones) : nullptr;
        } else if (blocks && block < numblocks && !ani.empty()) {
            const int64_t at = static_cast<int64_t>(blocks[block].datastart) + off +
                               static_cast<int64_t>(sizeof(fm::mstudio_frame_anim_t));
            if (at >= 0 && at + numbones <= static_cast<int64_t>(ani.size()))
                flags = reinterpret_cast<const uint8_t*>(ani.data()) + at;
        }
        for (int j = 0; flags && j < numbones; ++j)
            if (flags[j] & (fm::STUDIO_FRAME_ANIM_POS2 | fm::STUDIO_FRAME_CONST_POS2))
                return true;
    }
    return false;
}

// Sequence names in header order, deduped: the engine allows duplicates, the
// compiler does not, so repeats get an _N suffix to recompile.
std::vector<std::string> SequenceLabels(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioseqdesc_t* seqs =
        m.At<fm::mstudioseqdesc_t>(m.buf.data(), h.localseqindex, h.numlocalseq);
    std::vector<std::string> labels;
    if (!seqs || h.numlocalseq <= 0)
        return labels;
    std::map<std::string, int> labelSeen;
    for (int i = 0; i < h.numlocalseq; ++i) {
        std::string name = m.Str(&seqs[i], seqs[i].szlabelindex);
        std::string key = name;
        for (char& c : key) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        int& n = labelSeen[key];
        if (n++ > 0) name += "_" + std::to_string(n);
        labels.push_back(name);
    }
    return labels;
}

} // namespace mdldecompiler
