// mdlfile.h - the loaded .mdl plus the small readers every output writer shares.

#ifndef MDLDECOMPILER_MDLFILE_H
#define MDLDECOMPILER_MDLFILE_H

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "format/mdl.h"
#include "math/math.h"

namespace fm = pulse::format;
namespace pm = pulse::math;

namespace mdldecompiler {

// Emit stock studiomdl spellings by default; -newcommands selects newer commands.
// Set once from the command line; the mesh writer reads it too.
inline bool g_studiomdl = true;

// Launch-option gates. -nomesh/-noanimation suppress side-file writing only; the
// script keeps every command. -declaresequence writes a standalone .qci beside it.
// -datamodeljoints moves hitboxes/procedural/jiggle bones into a $datamodeljoints .dmx.
inline bool g_nomesh = false;
inline bool g_datamodeljoints = false;
inline bool g_noanim = false;
inline bool g_declareseq = false;

// A loaded file plus bounds-checked access. Every offset in a .mdl is
// attacker-controlled once the file is not ours, so nothing dereferences
// without a range check.
struct Mdl {
    std::vector<char> buf;
    std::vector<char> ani; // sibling .ani, loaded only when the block table is real
    const fm::studiohdr_t* hdr = nullptr;

    // A delta clip's IK touch error is re-baked by studiomdl against anims[0].
    // When that base does not reproduce the stored error, recovery finds the base
    // pose that does and routes every delta's `subtract` through a synthesized
    // a_bindpose holding it, so it lands at anims[0]. Set once before output.
    bool ikRecovered = false;
    std::vector<pm::Vector3> ikBasePos;
    std::vector<pm::RadianEuler> ikBaseRot;

    bool InRange(const void* base, size_t bytes) const {
        const char* p = static_cast<const char*>(base);
        return p >= buf.data() && p + bytes <= buf.data() + buf.size();
    }

    // A demand-loaded clip keeps its IK rules in the .ani at animblockikruleindex
    // (relative to the clip's own block), not in the .mdl. Returns null unless the
    // .ani is loaded and the span is in range.
    const fm::mstudioikrule_t* BlockIkRules(const fm::mstudioanimdesc_t& a) const {
        if (a.numikrules <= 0 || a.animblock <= 0 || ani.empty())
            return nullptr;
        const fm::mstudioanimblock_t* blocks =
            At<fm::mstudioanimblock_t>(buf.data(), hdr->animblockindex, hdr->numanimblocks);
        if (!blocks || a.animblock >= hdr->numanimblocks)
            return nullptr;
        const char* base = ani.data() + blocks[a.animblock].datastart + a.animblockikruleindex;
        const size_t need = sizeof(fm::mstudioikrule_t) * static_cast<size_t>(a.numikrules);
        if (base < ani.data() || base + need > ani.data() + ani.size())
            return nullptr;
        return reinterpret_cast<const fm::mstudioikrule_t*>(base);
    }

    // `base` is what the offset is relative to: the file start for studiohdr_t
    // fields, the owning struct for everything else.
    template <typename T>
    const T* At(const void* base, int32_t off, int count = 1) const {
        if (off == 0 || count <= 0)
            return nullptr;
        const T* p = reinterpret_cast<const T*>(static_cast<const char*>(base) + off);
        return InRange(p, sizeof(T) * static_cast<size_t>(count)) ? p : nullptr;
    }

    const char* Str(const void* base, int32_t off) const {
        const char* p = At<char>(base, off);
        if (!p)
            return "";
        // must terminate inside the file
        for (const char* q = p; q < buf.data() + buf.size(); ++q)
            if (*q == '\0')
                return p;
        return "";
    }
};

inline bool ReadWhole(const std::string& path, std::vector<char>& out) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f)
        return false;
    std::fseek(f, 0, SEEK_END);
    const long size = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (size <= 0) {
        std::fclose(f);
        return false;
    }
    out.resize(static_cast<size_t>(size));
    const size_t got = std::fread(out.data(), 1, out.size(), f);
    std::fclose(f);
    return got == out.size();
}

// Plain decimal, never an exponent - a QC reads better without 1.0488e-15.
// Trailing zeros are trimmed, and float noise below the last place lands on "0".
inline std::string F(float v) {
    char b[64];
    std::snprintf(b, sizeof b, "%.6f", v);
    std::string s = b;
    if (s.find('.') != std::string::npos) {
        s.erase(s.find_last_not_of('0') + 1);
        if (s.back() == '.')
            s.pop_back();
    }
    return (s == "-0") ? "0" : s;
}

// The frame behind a stored cycle fraction. A one-frame clip only has frame 0, which stock
// studiomdl stores as NaN (0 / 0).
inline long CycleFrame(float cycle, int numframes) {
    return numframes > 1 ? std::lround(cycle * static_cast<float>(numframes - 1)) : 0;
}

// One ramp frame of a layer. mdlcompiler stores a one-frame clip over a span of 1. Stock
// studiomdl divides by 0 there: frame 0 is NaN, and any other frame is infinite with its
// number lost, so it reads back as 1.
inline float LayerFrame(float cycle, int numframes) {
    if (std::isnan(cycle))
        return 0.0f;
    if (std::isinf(cycle))
        return cycle > 0.0f ? 1.0f : -1.0f;
    return cycle * static_cast<float>(std::max(numframes - 1, 1));
}

// A layer's start, peak, tail and end as a script writes them: raw pose units when a pose
// parameter drives it, else frames of the sequence's first animation.
inline std::array<float, 4> LayerRange(const fm::mstudioautolayer_t& layer, int numframes) {
    std::array<float, 4> range{layer.start, layer.peak, layer.tail, layer.end};
    if (!(layer.flags & fm::STUDIO_AL_POSE))
        for (float& value : range)
            value = LayerFrame(value, numframes);
    return range;
}

inline std::string V3(const pm::Vector3& v) {
    return F(v.x) + " " + F(v.y) + " " + F(v.z);
}

// Material names are matched by basename (MaterialNameMatches strips the
// stored path but not the query's), so a script has to name them bare.
inline std::string BaseName(const std::string& s) {
    const size_t slash = s.find_last_of("/\\");
    return slash == std::string::npos ? s : s.substr(slash + 1);
}

inline std::string StripExt(const std::string& s) {
    const size_t dot = s.find_last_of('.');
    const size_t slash = s.find_last_of("/\\");
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash))
        return s;
    return s.substr(0, dot);
}

// Reads the UTF-8 character at `at` and moves past it. False when it is malformed.
inline bool NextUtf8(const std::string& text, size_t& at, uint32_t& code) {
    const auto lead = static_cast<unsigned char>(text[at]);
    const int extra = lead < 0x80 ? 0 : lead >= 0xF0 ? 3 : lead >= 0xE0 ? 2 : 1;
    if ((lead >= 0x80 && lead < 0xC2) || lead > 0xF4 || at + extra >= text.size())
        return false;

    code = extra == 0 ? lead : lead & (0x3F >> extra);
    for (int i = 1; i <= extra; ++i) {
        const auto next = static_cast<unsigned char>(text[at + i]);
        if ((next & 0xC0) != 0x80)
            return false;
        code = code << 6 | (next & 0x3F);
    }
    at += extra + 1;

    const bool overlong = (extra == 2 && code < 0x800) || (extra == 3 && code < 0x10000);
    const bool surrogate = code >= 0xD800 && code <= 0xDFFF;
    return !overlong && !surrogate && code <= 0x10FFFF;
}

// A stored name is only usable in a script when it is printable, quote-free,
// single-line UTF-8 - obfuscators point names into a blob of decoy text.
inline bool CleanName(const std::string& n) {
    if (n.empty())
        return false;

    for (size_t at = 0; at < n.size();) {
        uint32_t code = 0;
        if (!NextUtf8(n, at, code))
            return false;
        if (code < 0x20 || (code >= 0x7F && code < 0xA0) || code == '"')
            return false;
    }
    return true;
}

inline bool IsAscii(const std::string& text) {
    return std::all_of(text.begin(), text.end(), [](unsigned char c) { return c < 0x80; });
}

// A name `%name` can spell in rule text: letters, digits, _ and non-ASCII characters, no digit first.
inline bool RuleCanSpell(const std::string& name) {
    const auto part = [](unsigned char c) { return c >= 0x80 || std::isalnum(c) || c == '_'; };
    return !name.empty() && !std::isdigit(static_cast<unsigned char>(name[0])) &&
           std::all_of(name.begin(), name.end(), part);
}

inline std::vector<std::string> TextureNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::string> names;
    const fm::mstudiotexture_t* tex =
        m.At<fm::mstudiotexture_t>(m.buf.data(), h.textureindex, h.numtextures);
    for (int i = 0; tex && i < h.numtextures; ++i)
        names.push_back(m.Str(&tex[i], tex[i].sznameindex));
    return names;
}

// Bone names are not trusted as read: obfuscators point them into a junk blob
// of decoy text, usually the same one for every bone, which would recompile
// into merged or unparseable bones. Anything that is not a clean, unique,
// single-line name becomes bone_<index>. Every writer takes its bone names from
// here, so a renamed bone stays consistent across attachments/hitboxes/ik.
inline std::vector<std::string> BoneNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::string> names;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    std::set<std::string> used;
    for (int i = 0; bones && i < h.numbones; ++i) {
        std::string n = m.Str(&bones[i], bones[i].sznameindex);
        if (!CleanName(n) || !used.insert(n).second) {
            n = "bone_" + std::to_string(i);
            used.insert(n);
        }
        names.push_back(n);
    }
    return names;
}

// The bind pose to trust, per bone. Obfuscators write a constant decoy into
// pos/rot while leaving poseToBone - what the renderer skins with - correct, so
// the stored pair is only kept when it agrees with the matrix. Every writer
// takes the skeleton from here, or the script and the DMX rig end up describing
// different skeletons.
struct LocalPose {
    pm::Vector3 pos{};
    pm::RadianEuler rot{};
    bool rebuilt = false;
};

inline std::vector<LocalPose> LocalPoses(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    std::vector<LocalPose> out;
    for (int i = 0; bones && i < h.numbones; ++i) {
        // poseToBone is model->bone, so its inverse is the bind pose and the
        // parent's poseToBone is already the inverse needed on the other side
        const int32_t p = bones[i].parent;
        const pm::matrix3x4 world = pm::MatrixInvert(bones[i].poseToBone);
        const pm::matrix3x4 local =
            (p >= 0 && p < h.numbones) ? pm::ConcatTransforms(bones[p].poseToBone, world) : world;

        // the round trip loses a little, so only a real disagreement counts
        pm::matrix3x4 stored;
        pm::AngleMatrix(bones[i].rot, bones[i].pos, stored);
        bool agrees = true;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c)
                agrees &= std::fabs(stored.m[r][c] - local.m[r][c]) < 0.01f;

        LocalPose lp;
        if (agrees) {
            lp.pos = bones[i].pos;
            lp.rot = bones[i].rot;
        } else {
            pm::MatrixAngles(local, lp.rot, lp.pos);
            lp.rebuilt = true;
        }
        out.push_back(lp);
    }
    return out;
}

// A local animation's script name, plus whether the script ever named it. An
// animation declared inline in a $sequence is stored as "@<sequence>", and that
// marker is the only record of which form was written; several implied blends in
// one grid share the name, so duplicates take an ordinal. The SMD writer names
// its files from here, so both halves of the decompile agree.
struct AnimRef {
    std::string name;
    bool implied = false;
};

inline std::vector<AnimRef> AnimRefs(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioanimdesc_t* a =
        m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    std::vector<AnimRef> refs;
    std::set<std::string> used;
    for (int i = 0; a && i < h.numlocalanim; ++i) {
        std::string n = m.Str(&a[i], a[i].sznameindex);
        const bool implied = !n.empty() && n[0] == '@';
        if (implied)
            n.erase(0, 1);
        if (!CleanName(n))
            n = "anim_" + std::to_string(i);
        std::string unique = n;
        for (int k = 2; !used.insert(unique).second; ++k)
            unique = n + "_" + std::to_string(k);
        refs.push_back({unique, implied});
    }
    return refs;
}

// The delta's subtract source isn't stored, only the flag. Use animation 0's
// frame 0 (the pose CalcBoneTransforms rebuilds deltas against) - a synthesized
// bind pose would shift animation 0 and misplace ik `touch` targets. The writer
// must subtract the same pose named here in `subtract`.
inline int SubtractBase(const Mdl& m, const std::vector<AnimRef>& refs) {
    if (m.ikRecovered)
        return -1; // route every delta through the recovered a_bindpose base
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioanimdesc_t* a =
        m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    for (int i = 0; a && i < h.numlocalanim; ++i)
        if (!refs[i].implied && !(a[i].flags & (fm::STUDIO_DELTA | fm::STUDIO_OVERRIDE)))
            return i;
    return -1;
}

// The clip a delta subtracts. A real clip earlier in the table is used when
// there is one; otherwise the decompile writes the bind pose out under this
// name, which is what the source almost certainly subtracted. Without
// a base there is no way to spell a delta at all - the clip recompiles as an
// absolute pose and loses STUDIO_DELTA. (wtf?)
inline constexpr char kBindPoseAnim[] = "a_bindpose";

// The synthesized clip's name: a_bindpose, numbered past any real clip called that.
inline std::string BindPoseName(const std::vector<AnimRef>& refs) {
    auto lower = [](std::string s) {
        for (char& c : s)
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        return s;
    };
    std::set<std::string> taken;
    for (const AnimRef& r : refs)
        taken.insert(lower(r.name));
    std::string name = kBindPoseAnim;
    for (int k = 2; taken.count(lower(name)); ++k)
        name = std::string(kBindPoseAnim) + "_" + std::to_string(k);
    return name;
}

inline std::string SubtractNameFor(const std::vector<AnimRef>& refs, int base, int i) {
    return (base >= 0 && base < i) ? refs[base].name : BindPoseName(refs);
}

// True when some delta clip has to fall back on that synthesized bind-pose clip.
inline bool NeedsBindPoseAnim(const Mdl& m, int base) {
    if (m.ikRecovered)
        return true; // the recovered base ships as the a_bindpose clip
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioanimdesc_t* a =
        m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    for (int i = 0; a && i < h.numlocalanim; ++i)
        if (!(a[i].flags & fm::STUDIO_OVERRIDE) && (a[i].flags & fm::STUDIO_DELTA) &&
            !(base >= 0 && base < i))
            return true;
    return false;
}

inline std::vector<std::string> IkChainNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::string> names;
    const fm::mstudioikchain_t* c =
        m.At<fm::mstudioikchain_t>(m.buf.data(), h.ikchainindex, h.numikchains);
    for (int i = 0; c && i < h.numikchains; ++i)
        names.push_back(m.Str(&c[i], c[i].sznameindex));
    return names;
}

// The `walkframe` control names, in the bit order LookupControl declares them.
struct MotionControl {
    int32_t bit;
    const char* name;
};
inline constexpr MotionControl kMotionControls[] = {
    {fm::STUDIO_X, "X"},     {fm::STUDIO_Y, "Y"},     {fm::STUDIO_Z, "Z"},
    {fm::STUDIO_XR, "XR"},   {fm::STUDIO_YR, "YR"},   {fm::STUDIO_ZR, "ZR"},
    {fm::STUDIO_LX, "LX"},   {fm::STUDIO_LY, "LY"},   {fm::STUDIO_LZ, "LZ"},
    {fm::STUDIO_LXR, "LXR"}, {fm::STUDIO_LYR, "LYR"}, {fm::STUDIO_LZR, "LZR"},
    {fm::STUDIO_LINEAR, "LM"}, {fm::STUDIO_QUADRATIC_MOTION, "LQ"},
};

// ikrule is an animation option, so the rules ride on whichever animation owns
// them - writing blend anim 0's set on the sequence would drop the rules of
// every other grid animation and desync the compiler's per-rule realign check.
// A chain's own height/pad/floor never reach the .mdl - only the resolved
// per-rule copies do - so those are always written out rather than inherited.
// The ramp and contact are cycle fractions of this animation. One line each,
// for the { } body of whatever declared the animation.
inline std::vector<std::string> IkRules(const Mdl& m, const fm::mstudioanimdesc_t& a) {
    // In-mdl rules for a resident clip; a demand-loaded clip's rules live in the
    // .ani and come back through BlockIkRules instead.
    const fm::mstudioikrule_t* rules =
        m.At<fm::mstudioikrule_t>(&a, a.ikruleindex, a.numikrules);
    if (!rules)
        rules = m.BlockIkRules(a);
    if (!rules)
        return {};
    const std::vector<std::string> chains = IkChainNames(m);
    const std::vector<std::string> boneNames = BoneNames(m);
    auto pick = [](const std::vector<std::string>& v, int i) {
        return (i >= 0 && static_cast<size_t>(i) < v.size()) ? v[i] : std::string();
    };
    std::vector<std::string> out;
    for (int k = 0; k < a.numikrules; ++k) {
        const fm::mstudioikrule_t& r = rules[k];
        std::string line = "ikrule \"" + pick(chains, r.chain) + "\"";
        switch (r.type) {
            case fm::IK_SELF: line += " touch \"" + pick(boneNames, r.bone) + "\""; break;
            case fm::IK_GROUND: line += " footstep"; break;
            case fm::IK_RELEASE: line += " release"; break;
            case fm::IK_ATTACHMENT:
                // raw string after the error streams, not the string table. A
                // block clip's rule sits in the .ani, out of m.Str's range, so its
                // attachment name comes back empty - unseen so far on real models.
                line += " attachment \"" + std::string(m.Str(&r, r.szattachmentindex)) + "\"";
                break;
            default:
                // IK_WORLD / IK_UNLATCH: no script spelling to write back
                continue;
        }
        line += " height " + F(r.height) + " radius " + F(r.radius) + " floor " + F(r.floor);
        // -1 is the "never set" the parser starts from; it survives as a
        // negative cycle
        if (r.contact >= 0.0f)
            line += " contact " + std::to_string(CycleFrame(r.contact, a.numframes));
        line += " range " + std::to_string(CycleFrame(r.start, a.numframes)) + " " +
                std::to_string(CycleFrame(r.peak, a.numframes)) + " " +
                std::to_string(CycleFrame(r.tail, a.numframes)) + " " +
                std::to_string(CycleFrame(r.end, a.numframes));
        // A delta clip's touch error re-bakes against anims[0], so it round-trips
        // only when that base holds the grip pose. RecoverIkBase finds it and
        // ships it as a_bindpose (see Mdl::ikRecovered); the rule itself stays a
        // plain touch.
        out.push_back(std::move(line));
    }
    return out;
}

// A stereo flex is one delta split across two descs. DMX names them <base>L
// then <base>R, the VTA `split` path every v44-48 model came from names them
// <base>R then <base>L - same per-vertex side either way, so a VTA pair
// re-emitted under DMX naming needs its balance flipped or the halves swap.
inline bool StereoBase(const std::string& desc, const std::string& pair, std::string& base,
                       bool& vtaOrder) {
    if (desc.size() < 2 || pair.size() != desc.size())
        return false;
    base = desc.substr(0, desc.size() - 1);
    if (desc.back() == 'L' && pair == base + "R") {
        vtaOrder = false;
        return true;
    }
    if (desc.back() == 'R' && pair == base + "L") {
        vtaOrder = true;
        return true;
    }
    return false;
}

// Runs fn(flex) over every morph in the file.
template <typename F>
void ForEachFlex(const Mdl& m, F fn) {
    const fm::studiohdr_t& h = *m.hdr;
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
                for (int n = 0; fx && n < meshes[k].numflexes; ++n)
                    fn(fx[n]);
            }
        }
    }
}

// The flexdescs a flex rule writes or reads. Both halves of a stereo pair count
// when a rule uses either, since they share one name.
inline std::vector<bool> RuleFlexDescs(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<bool> used(h.numflexdesc > 0 ? h.numflexdesc : 0, false);
    const auto mark = [&](int32_t desc) {
        if (desc >= 0 && desc < h.numflexdesc)
            used[desc] = true;
    };

    const fm::mstudioflexrule_t* rules =
        m.At<fm::mstudioflexrule_t>(m.buf.data(), h.flexruleindex, h.numflexrules);
    for (int i = 0; rules && i < h.numflexrules; ++i) {
        mark(rules[i].flex);
        const fm::mstudioflexop_t* ops =
            m.At<fm::mstudioflexop_t>(&rules[i], rules[i].opindex, rules[i].numops);
        for (int k = 0; ops && k < rules[i].numops; ++k)
            if (ops[k].op == fm::STUDIO_FETCH2)
                mark(ops[k].d.index);
    }

    ForEachFlex(m, [&](const fm::mstudioflex_t& fx) {
        const int32_t desc = fx.flexdesc, pair = fx.flexpair;
        if (pair <= 0 || desc < 0 || desc >= h.numflexdesc || pair >= h.numflexdesc)
            return;
        if (used[desc] || used[pair])
            used[desc] = used[pair] = true;
    });
    return used;
}

// Flex desc names get the same treatment as bone names, and for a sharper
// reason: an obfuscator points every desc at one empty string, which collapses
// every morph target onto a single DMX delta state and leaves every $flexrule
// naming "". Junk or duplicated becomes flex<index> - no underscore, a DMX
// importer reads that as the separator between the halves of a corrective.
//
// A non-ASCII name that a rule uses but rule text cannot spell, such as one with
// a space, is renamed the same way so the script still compiles.
inline std::vector<std::string> FlexDescNames(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::vector<std::string> names;
    const fm::mstudioflexdesc_t* d =
        m.At<fm::mstudioflexdesc_t>(m.buf.data(), h.flexdescindex, h.numflexdesc);
    const std::vector<bool> inRule = RuleFlexDescs(m);
    std::set<std::string> used;
    std::vector<bool> renamed;
    for (int i = 0; d && i < h.numflexdesc; ++i) {
        std::string n = m.Str(&d[i], d[i].szFACSindex);
        const bool unspellable = inRule[i] && !IsAscii(n) && !RuleCanSpell(n);
        const bool junk = !CleanName(n) || unspellable || !used.insert(n).second;
        if (junk) {
            n = "flex" + std::to_string(i);
            used.insert(n);
        }
        renamed.push_back(junk);
        names.push_back(n);
    }

    // A stereo pair is rebuilt from ONE delta as <name>L/<name>R, so a renamed
    // pair has to keep that convention or nothing - no $flexrule, no $eyelid -
    // can name either half again.
    ForEachFlex(m, [&](const fm::mstudioflex_t& fx) {
        const int32_t desc = fx.flexdesc, pair = fx.flexpair;
        if (pair <= 0 || desc < 0 || desc >= h.numflexdesc || pair >= h.numflexdesc)
            return;
        if (!renamed[desc] || !renamed[pair])
            return;
        names[desc] = "flex" + std::to_string(desc) + "L";
        names[pair] = "flex" + std::to_string(desc) + "R";
    });
    return names;
}

// --- eyelids ----------------------------------------------------------------

inline constexpr const char* kLidSlot[3] = {"lowerer", "neutral", "raiser"};

// All three lid poses hang off ONE flexdesc, told apart only by their target
// window: the lowerer opens at -11, the raiser closes at 11.
inline int LidSlot(const fm::mstudioflex_t& fx) {
    if (fx.target0 <= -11.0f)
        return 0;
    if (fx.target3 >= 11.0f)
        return 2;
    return 1;
}

// The descs an eyeball drives its lid morph through.
inline std::set<int> LidDescs(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    std::set<int> lids;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    for (int i = 0; parts && i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j) {
            const fm::mstudioeyeball_t* eb = m.At<fm::mstudioeyeball_t>(
                &models[j], models[j].eyeballindex, models[j].numeyeballs);
            for (int k = 0; eb && k < models[j].numeyeballs; ++k)
                // desc 0 is a real lid desc, not "unset" - an unauthored lid
                // gets the shared "dummy_eyelid" desc, never index 0
                for (int32_t d : {eb[k].upperlidflexdesc, eb[k].lowerlidflexdesc})
                    if (d >= 0 && d < h.numflexdesc)
                        lids.insert(d);
        }
    }
    return lids;
}

// The compiler bakes its 90 degree yaw into a $staticprop's vertices, attachments and hull instead of
// its animation. This takes the baked data back to the source's space; identity for other models.
inline pm::matrix3x4 StaticPropUnturn(const Mdl& m) {
    pm::matrix3x4 unturn;
    if (m.hdr->flags & fm::STUDIOHDR_FLAGS_STATIC_PROP) {
        unturn.m[0][0] = 0.0f;
        unturn.m[0][1] = 1.0f;
        unturn.m[1][0] = -1.0f;
        unturn.m[1][1] = 0.0f;
    }
    return unturn;
}

// $upaxis Y detection: the compiler bakes eyeball->up through g_defaultrotation
// and poseToBone. Pull it back; y~=1 means the model was compiled $upaxis Y.
// No eyeballs -> Z (no $upaxis emitted).
inline bool ModelUsesUpAxisY(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones)
        return false;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    for (int i = 0; parts && i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j) {
            const fm::mstudioeyeball_t* eb = m.At<fm::mstudioeyeball_t>(
                &models[j], models[j].eyeballindex, models[j].numeyeballs);
            for (int k = 0; eb && k < models[j].numeyeballs; ++k) {
                if (eb[k].bone < 0 || eb[k].bone >= h.numbones)
                    continue;
                pm::Vector3 tmp = pm::VectorIRotate(eb[k].up, bones[eb[k].bone].poseToBone);
                return tmp.y > 0.99f; // first valid eyeball decides
            }
        }
    }
    return false;
}

// A lid pose's delta name. NOT "<desc>_<slot>" - that is the slot flexdesc
// $eyelid creates, and a delta of the same name would apply the morph twice.
inline std::string LidDeltaName(const std::string& desc, int slot) {
    return desc + "_lid_" + kLidSlot[slot];
}

// A lid flexdesc's role: which lid it drives, and whether its eyeball is the
// model's left. Script X becomes model Y under the default +90 yaw, so a
// positive script X is the model's left.
struct LidRole {
    const char* type = "upper";
    bool left = false;
};

inline std::map<int, LidRole> LidRoles(const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    std::map<int, LidRole> out;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    for (int i = 0; parts && i < h.numbodyparts; ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (int j = 0; models && j < parts[i].nummodels; ++j) {
            const fm::mstudioeyeball_t* eb = m.At<fm::mstudioeyeball_t>(
                &models[j], models[j].eyeballindex, models[j].numeyeballs);
            for (int k = 0; eb && k < models[j].numeyeballs; ++k) {
                pm::Vector3 org = eb[k].org;
                if (bones && eb[k].bone >= 0 && eb[k].bone < h.numbones)
                    org = pm::VectorITransform(eb[k].org, bones[eb[k].bone].poseToBone);
                const bool left = org.x >= 0.0f;
                if (eb[k].upperlidflexdesc >= 0 && eb[k].upperlidflexdesc < h.numflexdesc)
                    out[eb[k].upperlidflexdesc] = {"upper", left};
                if (eb[k].lowerlidflexdesc >= 0 && eb[k].lowerlidflexdesc < h.numflexdesc)
                    out[eb[k].lowerlidflexdesc] = {"lower", left};
            }
        }
    }
    return out;
}

// The name a flex's vertex data is written out under: a lid pose gets one per
// slot, a stereo pair collapses back to the delta it was split from, everything
// else keeps the desc name.
// stock's dmxeyelid takes ONE delta per slot and splits it L/R by balance, so
// under -studiomdl the two eyes' lid poses merge into a per-lid delta.
inline std::string DeltaName(const std::vector<std::string>& descs,
                             const std::map<int, LidRole>& lids, const fm::mstudioflex_t& fx) {
    if (fx.flexdesc < 0 || static_cast<size_t>(fx.flexdesc) >= descs.size())
        return std::string();
    const std::string& d = descs[fx.flexdesc];
    const auto lid = lids.find(fx.flexdesc);
    if (lid != lids.end())
        return LidDeltaName(g_studiomdl ? lid->second.type : d, LidSlot(fx));
    std::string base;
    bool vtaOrder = false;
    if (fx.flexpair > 0 && static_cast<size_t>(fx.flexpair) < descs.size() &&
        StereoBase(d, descs[fx.flexpair], base, vtaOrder))
        return base;
    return d;
}

// True when the file's stereo pairs are <base>R/<base>L. One answer per file:
// balance is a per-vertex mesh stream shared by every delta, so the flip it
// implies cannot be made per-delta.
inline bool VtaStereoOrder(const Mdl& m, const std::vector<std::string>& descs) {
    bool vta = false;
    ForEachFlex(m, [&](const fm::mstudioflex_t& fx) {
        const size_t d = static_cast<size_t>(fx.flexdesc), p = static_cast<size_t>(fx.flexpair);
        std::string base;
        bool one = false;
        if (fx.flexpair > 0 && d < descs.size() && p < descs.size() &&
            StereoBase(descs[d], descs[p], base, one) && one)
            vta = true;
    });
    return vta;
}

// Which descs a recompile will actually recreate: mono under the desc's own
// name, stereo under <delta>L/<delta>R, lid descs rebuilt by $eyelid. A desc
// that does not come back out is unreachable, and a $flexrule naming it has to
// go out commented.
inline std::vector<bool> DescIsReproducible(const Mdl& m, const std::vector<std::string>& descs) {
    std::vector<bool> ok(descs.size(), true);
    const std::set<int> lids = LidDescs(m);
    ForEachFlex(m, [&](const fm::mstudioflex_t& fx) {
        const size_t d = static_cast<size_t>(fx.flexdesc), p = static_cast<size_t>(fx.flexpair);
        if (fx.flexdesc < 0 || d >= descs.size() || lids.count(fx.flexdesc))
            return;
        if (fx.flexpair <= 0) {
            ok[d] = true; // mono: the delta carries the desc's own name
            return;
        }
        std::string base;
        bool vtaOrder = false;
        const bool split =
            p < descs.size() && StereoBase(descs[d], descs[p], base, vtaOrder);
        ok[d] = split;
        if (p < descs.size())
            ok[p] = split;
    });
    return ok;
}

} // namespace mdldecompiler

#endif // MDLDECOMPILER_MDLFILE_H
