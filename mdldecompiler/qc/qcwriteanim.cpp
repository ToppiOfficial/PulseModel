// qcwriteanim.cpp - pose parameters, IK, weight lists, animations and sequences of the .qc.

#include "qc/qcwriter.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "apioutput.h"
#include "assets/animwrite.h"
#include "read/mdlread.h"

namespace mdldecompiler {

// $poseparameter <name> <min> <max> [wrap | loop <v>]. "wrap" is just a loop of
// exactly the range, so it is spelled back that way when it fits.
void WritePoseParams(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioposeparamdesc_t* pp = m.At<fm::mstudioposeparamdesc_t>(
        m.buf.data(), h.localposeparamindex, h.numlocalposeparameters);
    if (!pp || h.numlocalposeparameters <= 0)
        return;
    q.Blank();
    for (int i = 0; i < h.numlocalposeparameters; ++i) {
        std::string line = "$poseparameter \"" + std::string(m.Str(&pp[i], pp[i].sznameindex)) +
                           "\" " + F(pp[i].start) + " " + F(pp[i].end);
        if (pp[i].flags & fm::STUDIO_LOOPING)
            line += (pp[i].loop == pp[i].end - pp[i].start) ? " wrap" : " loop " + F(pp[i].loop);
        q.Line(line);
    }
}

// $ikchain / $ikautoplaylock. The chain's height/pad/floor/center clauses are
// never written to the .mdl - they only feed the ik rules inside sequences -
// so only the end bone and the knee direction come back.
void WriteIk(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioikchain_t* chains =
        m.At<fm::mstudioikchain_t>(m.buf.data(), h.ikchainindex, h.numikchains);
    if (!chains || h.numikchains <= 0)
        return;
    const std::vector<std::string> boneNames = BoneNames(m);
    auto pick = [&](int32_t i) {
        return (i >= 0 && static_cast<size_t>(i) < boneNames.size()) ? boneNames[i]
                                                                     : std::string();
    };

    const std::vector<std::string> chainNames = IkChainNames(m);
    q.Blank();
    for (int i = 0; i < h.numikchains; ++i) {
        const fm::mstudioiklink_t* links =
            m.At<fm::mstudioiklink_t>(&chains[i], chains[i].linkindex, chains[i].numlinks);
        // link[2] is the bone the script named; [1]/[0] are its parents
        std::string line = "$ikchain \"" + chainNames[i] + "\" \"" +
                           (links && chains[i].numlinks >= 3 ? pick(links[2].bone) : std::string()) +
                           "\"";
        // always emit knee, including 0 0 0
        if (links && chains[i].numlinks >= 1)
            line += " knee " + V3(links[0].kneeDir);
        q.Line(line);
    }

    const fm::mstudioiklock_t* locks =
        m.At<fm::mstudioiklock_t>(m.buf.data(), h.localikautoplaylockindex,
                                  h.numlocalikautoplaylocks);
    if (!locks || h.numlocalikautoplaylocks <= 0)
        return;
    q.Blank();
    for (int i = 0; i < h.numlocalikautoplaylocks; ++i) {
        const std::string name =
            (locks[i].chain >= 0 && static_cast<size_t>(locks[i].chain) < chainNames.size())
                ? chainNames[locks[i].chain]
                : std::string();
        q.Line("$ikautoplaylock \"" + name + "\" " + F(locks[i].flPosWeight) + " " +
               F(locks[i].flLocalQWeight));
    }
}

void WriteWeightLists(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    const WeightLists w = GatherWeightLists(m);
    const auto& lists = w.lists;
    if (!bones || lists.empty())
        return;

    // Written as the entries that differ from what the resolver rebuilds: a
    // root seeds at 1 in the default list and 0 in a named one, and every other
    // bone inherits its parent's weight.
    const std::vector<std::string> names = BoneNames(m);
    auto body = [&](const std::vector<float>& w, float rootSeed) {
        for (int b = 0; b < h.numbones; ++b) {
            const int32_t p = bones[b].parent;
            const float pred = (p >= 0 && p < b) ? w[p] : rootSeed;
            // nonzero weights ride inheritance; a 0 is always spelled out so a
            // masked-out bone is never mistaken for an inherited default.
            if (w[b] != pred || w[b] == 0.0f)
                q.Line("    \"" + names[b] + "\" " + F(w[b]));
        }
    };

    q.Blank();
    // one list and no sequence left on the plain default means every sequence
    // shared it - which is what $defaultweightlist does
    if (w.DefaultApplies()) {
        q.Line("$defaultweightlist {");
        body(lists[0].second, 1.0f);
        q.Line("}");
        return;
    }
    for (const auto& l : lists) {
        q.Line("$weightlist \"" + l.first + "\" {");
        body(l.second, 0.0f);
        q.Line("}");
    }
}

// $sectionframes / $animblocksize / $bonesaveframe - compression sectioning and
// demand loading. A .ani exists iff the block table has real entries; index 0 is
// the pseudo block meaning "in the .mdl".
void WriteAnimBlocks(Qc& q, const Mdl& m, const std::string& mdlPath) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioanimdesc_t* a =
        m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    if (!a || h.numlocalanim <= 0)
        return;
    std::vector<std::string> lines;

    // Every clip at or over the frame limit was sectioned, all at the same
    // length. Any limit above the longest unsectioned clip and at or below the
    // shortest sectioned one reproduces the file, so prefer the default 120.
    int section = 0, sectioned = 0, plain = 0;
    bool frameanim = false;
    for (int i = 0; i < h.numlocalanim; ++i) {
        if (a[i].flags & fm::STUDIO_OVERRIDE)
            continue;
        frameanim |= (a[i].flags & fm::STUDIO_FRAMEANIM) != 0;
        const int frames = a[i].numframes > 0 ? a[i].numframes : 1;
        if (a[i].sectionframes > 0) {
            section = a[i].sectionframes;
            if (!sectioned || frames < sectioned)
                sectioned = frames;
        } else if (frames > plain) {
            plain = frames;
        }
    }
    const int limit = (section && plain < 120 && 120 <= sectioned) ? 120 : sectioned;
    if (section && (section != 30 || limit != 120))
        lines.push_back("$sectionframes " + std::to_string(section) + " " + std::to_string(limit));

    const fm::mstudioanimblock_t* blocks =
        m.At<fm::mstudioanimblock_t>(m.buf.data(), h.animblockindex, h.numanimblocks);
    if (blocks && h.numanimblocks > 1) {
        auto len = [&](int i) {
            const int64_t n = static_cast<int64_t>(blocks[i].dataend) - blocks[i].datastart;
            return n > 0 ? static_cast<size_t>(n) : size_t(0);
        };
        // A block closes BEFORE the section that would push it over
        // $animblocksize, so a closed block that took more than one section is a
        // lower bound on it - and blocks pack tight, so the largest such block
        // rounded up to the next KB lands on the authored value. A block holding
        // one oversized section overshoots the limit instead and is no evidence.
        const int last = h.numanimblocks - 1;
        std::vector<int> sections(static_cast<size_t>(h.numanimblocks), 0);
        for (int i = 0; i < h.numlocalanim; ++i) {
            if (a[i].flags & fm::STUDIO_OVERRIDE)
                continue;
            const int frames = a[i].numframes > 0 ? a[i].numframes : 1;
            const int n = a[i].sectionframes > 0 ? frames / a[i].sectionframes + 2 : 0;
            const fm::mstudioanimsections_t* s =
                n ? m.At<fm::mstudioanimsections_t>(&a[i], a[i].sectionindex, n) : nullptr;
            for (int w = 0; w < (s ? n : 1); ++w) {
                const int32_t blk = s ? s[w].animblock : a[i].animblock;
                if (blk > 0 && blk < h.numanimblocks)
                    ++sections[static_cast<size_t>(blk)];
            }
        }
        size_t est = 0;
        for (int i = 1; i < last; ++i)
            if (sections[static_cast<size_t>(i)] > 1 && len(i) > est)
                est = len(i);
        // no block ever took a second section: fall back to the longest one,
        // which is all the file still says
        if (!est)
            for (int i = 1; i <= last; ++i)
                est = std::max(est, len(i));
        const int kb = std::max<int>(1, static_cast<int>((est + 1023) / 1024));

        std::vector<char> ani;
        ReadWhole(StripExt(mdlPath) + ".ani", ani);
        std::string cmd = "$animblocksize " + std::to_string(kb);
        if (!frameanim)
            cmd += " lowres";
        else if (AnimBlockHighRes(m, a, h.numlocalanim, h.numbones, blocks, h.numanimblocks, ani))
            cmd += " highres";
        lines.push_back(cmd + "  // KB; estimated from where the blocks fell");

        // Stating any entry replaces the writer's automatic choice for EVERY
        // bone, so every flagged bone is listed.
        const fm::mstudiobone_t* bones =
            m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
        const std::vector<std::string> names = BoneNames(m);
        for (int i = 0; bones && i < h.numbones; ++i) {
            std::string o;
            if (bones[i].flags & fm::BONE_HAS_SAVEFRAME_POS)
                o += " position";
            if ((bones[i].flags & fm::BONE_HAS_SAVEFRAME_ROT32) ||
                (DmxModelVersion() == 1 && (bones[i].flags & fm::BONE_HAS_SAVEFRAME_ROT64)))
                o += " rotation";
            if (DmxModelVersion() != 1 && (bones[i].flags & fm::BONE_HAS_SAVEFRAME_ROT64))
                o += " rotation64";
            if (!o.empty())
                lines.push_back("$bonesaveframe \"" + names[i] + "\"" + o);
        }
    }

    if (lines.empty())
        return;
    q.Blank();
    for (const std::string& l : lines)
        q.Line(l);
}

// The options an animation carries, shared by $animation and the inline form.
// One per line so the result stays editable; the bare flags share the fps line
// because they read as one clause and never need arguments.
static std::vector<std::string> AnimOptions(const Mdl& m, const fm::mstudioanimdesc_t& a,
                                     const std::string& subtract) {
    std::string first = "fps " + F(a.fps);
    if (a.flags & fm::STUDIO_LOOPING)
        first += " loop";
    if (a.flags & fm::STUDIO_NOFORCELOOP)
        first += " noforceloop";
    if (a.flags & fm::STUDIO_SNAP)
        first += " snap";
    if (a.flags & fm::STUDIO_POST)
        first += " post";
    std::vector<std::string> out{std::move(first)};
    if ((a.flags & fm::STUDIO_DELTA) && !subtract.empty())
        out.push_back("subtract \"" + subtract + "\" 0");
    // walkframe, one per stored movement key and in the same order - the
    // compiler chains each from the previous key's end frame. smdwrite.cpp puts
    // the travel back into the clip so there is something left to extract.
    const fm::mstudiomovement_t* mv =
        m.At<fm::mstudiomovement_t>(&a, a.movementindex, a.nummovements);
    for (int k = 0; mv && k < a.nummovements; ++k) {
        std::string ctrl;
        for (const auto& c : kMotionControls)
            if (mv[k].motionflags & c.bit)
                ctrl += " " + std::string(c.name);
        if (!ctrl.empty())
            out.push_back("walkframe " + std::to_string(mv[k].endframe) + ctrl);
    }
    // demand loading: which side of the .ani this clip's data actually landed on
    if (m.hdr->numanimblocks > 1) {
        const BlockUse u = AnimBlockUse(m, a);
        if (!u.external)
            out.push_back("noanimblock");
        else if (u.localSections > 0)
            out.push_back("noanimblockstall nostallframes " +
                          std::to_string(u.localSections * a.sectionframes));
    }
    for (std::string& r : IkRules(m, a))
        out.push_back(std::move(r));
    return out;
}

// $animation / $declareanimation, naming the clip animwrite.cpp put in anims/.
// An implied animation is skipped - it goes back inside its own $sequence.
void WriteAnimations(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioanimdesc_t* a =
        m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    if (!a || h.numlocalanim <= 0)
        return;
    const std::vector<AnimRef> refs = AnimRefs(m);
    const int base = SubtractBase(m, refs);

    std::vector<std::string> lines;
    bool prevBlock = false; // a { } body gets a blank line either side
    // declared first so every delta below can name it
    if (NeedsBindPoseAnim(m, base)) {
        const std::string bindName = BindPoseName(refs);
        lines.push_back("$animation \"" + bindName + "\" \"" + AnimFile(bindName) +
                        "\" fps 30  // the pose the deltas subtract");
    }
    for (int i = 0; i < h.numlocalanim; ++i) {
        if (a[i].flags & fm::STUDIO_OVERRIDE) {
            lines.push_back("$declareanimation \"" + refs[i].name + "\"");
            continue;
        }
        if (refs[i].implied)
            continue;
        const std::string decl =
            "$animation \"" + refs[i].name + "\" \"" + AnimFile(refs[i].name) + "\" ";
        const std::string frames = "  // " + std::to_string(a[i].numframes) + " frames";
        // more than one option takes the { } body - one per line, editable
        const std::vector<std::string> opts = AnimOptions(m, a[i], SubtractNameFor(refs, base, i));
        const bool block = opts.size() > 1;
        if (!lines.empty() && (block || prevBlock))
            lines.push_back("");
        prevBlock = block;
        if (!block) {
            lines.push_back(decl + opts[0] + frames);
            continue;
        }
        lines.push_back(decl + "{" + frames);
        for (const std::string& o : opts)
            lines.push_back("    " + o);
        lines.push_back("}");
    }
    if (lines.empty())
        return;

    q.Blank();
    for (const std::string& l : lines)
        q.Line(l);
}

// -declaresequence: the whole sequence order as a standalone .qci to paste into a
// model that $includemodel's this one. Not $include'd into this model's own qc.
void WriteDeclareSequenceFile(const Mdl& m, const std::string& dir) {
    const std::vector<std::string> labels = SequenceLabels(m);
    if (labels.empty())
        return;
    const std::string name = BaseName(dir) + "_declaresequence.qci";
    std::FILE* f = std::fopen((std::filesystem::path(dir) / name).string().c_str(), "wb");
    if (!f) {
        std::printf("\ncould not write %s\n", name.c_str());
        return;
    }
    for (const std::string& l : labels)
        std::fprintf(f, "$declaresequence \"%s\"\n", l.c_str());
    std::fclose(f);
    std::printf("\nwrote %s (%zu sequences)\n", name.c_str(), labels.size());
    RecordOutput((std::filesystem::path(dir) / name).string());
}

// $sequence / $declaresequence, in file order: the two interleave, and that
// order is the sequence index every activity lookup and $includemodel override
// resolves against.
void WriteSequences(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioseqdesc_t* seqs =
        m.At<fm::mstudioseqdesc_t>(m.buf.data(), h.localseqindex, h.numlocalseq);
    if (!seqs || h.numlocalseq <= 0)
        return;
    const fm::mstudioanimdesc_t* anims =
        m.At<fm::mstudioanimdesc_t>(m.buf.data(), h.localanimindex, h.numlocalanim);
    const std::vector<AnimRef> animRefs = AnimRefs(m);
    const int subBase = SubtractBase(m, animRefs);
    const std::vector<std::string> boneNames = BoneNames(m);
    const std::vector<std::string> poses = PoseParamNames(m);
    const std::vector<std::string> nodes = NodeNames(m);
    const std::vector<std::string> chains = IkChainNames(m);
    const WeightLists weights = GatherWeightLists(m);
    const std::vector<std::string> labels = SequenceLabels(m);
    auto pick = [](const std::vector<std::string>& v, int i) {
        return (i >= 0 && static_cast<size_t>(i) < v.size()) ? v[i] : std::string();
    };

    bool prevDeclare = false;
    for (int i = 0; i < h.numlocalseq; ++i) {
        const fm::mstudioseqdesc_t& s = seqs[i];
        const bool declare = (s.flags & fm::STUDIO_OVERRIDE) != 0;
        if (!declare || !prevDeclare) // a run of declares stays one tight block
            q.Blank();
        prevDeclare = declare;
        if (declare) {
            q.Line("$declaresequence \"" + labels[i] + "\"");
            continue;
        }
        q.Line("$sequence \"" + labels[i] + "\" {");
        auto opt = [&](const std::string& line) { q.Line("    " + line); };

        // blend grid. The grid is stored in the order the script listed it, so
        // it reads straight back; groupsize only says how to fold it.
        const int g0 = s.groupsize[0] > 0 ? s.groupsize[0] : 1;
        const int g1 = s.groupsize[1] > 0 ? s.groupsize[1] : 1;
        const int16_t* grid = m.At<int16_t>(&s, s.animindexindex, g0 * g1);
        int32_t animFlags = 0;
        for (int k = 0; grid && k < g0 * g1; ++k) {
            const bool known = grid[k] >= 0 && grid[k] < static_cast<int>(animRefs.size());
            if (!known) {
                opt("\"\"");
                continue;
            }
            // an implied animation was written inline as a file, not by name
            const AnimRef& r = animRefs[grid[k]];
            opt(r.implied ? "\"" + AnimFile(r.name) + "\"  // " +
                                std::to_string(anims[grid[k]].numframes) + " frames"
                          : "\"" + r.name + "\"");
            animFlags |= anims[grid[k]].flags;
        }
        if (g0 * g1 > 1)
            opt("blendwidth " + std::to_string(g0));

        // events and layer ramps are stored as cycle fractions of blend anim 0,
        // which is what turns them back into the frames a script writes
        const int anim0 = (grid && g0 * g1 > 0) ? grid[0] : -1;
        // animation options in a sequence body land on blend animation 0, so
        // they only belong here when that one was declared inline
        if (anims && anim0 >= 0 && anim0 < h.numlocalanim && animRefs[anim0].implied)
            for (const std::string& o :
                 AnimOptions(m, anims[anim0], SubtractNameFor(animRefs, subBase, anim0)))
                opt(o);
        const float lastframe = (anims && anim0 >= 0 && anim0 < h.numlocalanim)
                                    ? static_cast<float>(anims[anim0].numframes - 1)
                                    : 0.0f;

        const char* act = m.Str(&s, s.szactivitynameindex);
        if (*act)
            opt("activity \"" + std::string(act) + "\" " + std::to_string(s.actweight));

        // a sequence ORs in its animations' flags, so only a bit they do not
        // carry can have come from a sequence option
        const int32_t f = s.flags & ~animFlags;
        if (f & fm::STUDIO_SNAP)
            opt("snap");
        if (f & fm::STUDIO_AUTOPLAY)
            opt("autoplay");
        if (f & fm::STUDIO_HIDDEN)
            opt("hidden");
        if (f & fm::STUDIO_REALTIME)
            opt("realtime");
        if (f & fm::STUDIO_WORLD_AND_RELATIVE)
            opt("worldrelative");
        else if (f & fm::STUDIO_WORLD)
            opt("worldspace");
        // `delta` is DELTA|POST and `predelta` is DELTA alone. Read off the full
        // flags: `subtract` sets the clip's DELTA after the sequence ORs in clip
        // flags, so only these options can put the bit back on the sequence.
        if (s.flags & fm::STUDIO_DELTA) {
            opt((s.flags & fm::STUDIO_POST) ? "delta" : "predelta");
        } else if ((f & fm::STUDIO_POST) &&
                   !(f & (fm::STUDIO_WORLD | fm::STUDIO_WORLD_AND_RELATIVE))) {
            opt("post");
        }
        if (f & fm::STUDIO_ROOTXFORM)
            opt("rootdriver \"" + pick(boneNames, s.rootDriverIndex) + "\"");
        if (s.flags & fm::STUDIO_CYCLEPOSE)
            opt("posecycle \"" + pick(poses, s.cycleposeindex) + "\"");

        if (s.fadeintime != 0.2f)
            opt("fadein " + F(s.fadeintime));
        if (s.fadeouttime != 0.2f)
            opt("fadeout " + F(s.fadeouttime));

        // calcblend's measured range lands in the same fields, so it comes back
        // as a plain blend - the same grid without needing the attachment
        for (int p = 0; p < 2; ++p)
            if (s.paramindex[p] >= 0)
                opt("blend \"" + pick(poses, s.paramindex[p]) + "\" " + F(s.paramstart[p]) +
                    " " + F(s.paramend[p]));

        const fm::mstudioautolayer_t* al =
            m.At<fm::mstudioautolayer_t>(&s, s.autolayerindex, s.numautolayers);
        for (int k = 0; al && k < s.numautolayers; ++k) {
            std::string tail;
            if (al[k].flags & fm::STUDIO_AL_LOCAL)
                tail += " local";
            if (al[k].flags & fm::STUDIO_AL_XFADE)
                tail += " xfade";
            if (al[k].flags & fm::STUDIO_AL_SPLINE)
                tail += " spline";
            if (al[k].flags & fm::STUDIO_AL_NOBLEND)
                tail += " noblend";
            if (al[k].flags & fm::STUDIO_AL_POSE)
                tail += " poseparameter \"" + pick(poses, al[k].iPose) + "\"";
            const std::string target = "\"" + pick(labels, al[k].iSequence) + "\"";
            const bool ramp = al[k].start || al[k].peak || al[k].tail || al[k].end;
            // addlayer is the no-ramp form and takes nothing but `local`
            if (!ramp && (al[k].flags & ~fm::STUDIO_AL_LOCAL) == 0) {
                opt("addlayer " + target + tail);
                continue;
            }
            // a pose-driven layer keeps raw pose units; everything else is a
            // cycle fraction of this sequence's first animation
            const float sc = (al[k].flags & fm::STUDIO_AL_POSE) ? 1.0f : lastframe;
            opt("blendlayer " + target + " " + F(al[k].start * sc) + " " + F(al[k].peak * sc) +
                " " + F(al[k].tail * sc) + " " + F(al[k].end * sc) + tail);
        }

        const fm::mstudioiklock_t* locks =
            m.At<fm::mstudioiklock_t>(&s, s.iklockindex, s.numiklocks);
        for (int k = 0; locks && k < s.numiklocks; ++k)
            opt("iklock \"" + pick(chains, locks[k].chain) + "\" " + F(locks[k].flPosWeight) +
                " " + F(locks[k].flLocalQWeight));

        const fm::mstudioevent_t* ev = m.At<fm::mstudioevent_t>(&s, s.eventindex, s.numevents);
        for (int k = 0; ev && k < s.numevents; ++k) {
            const std::string id =
                (ev[k].type & fm::NEW_EVENT_STYLE)
                    ? "\"" + std::string(m.Str(&ev[k], ev[k].szeventindex)) + "\""
                    : std::to_string(ev[k].event);
            std::string line = "event " + id + " " +
                               std::to_string(std::lround(ev[k].cycle * lastframe));
            const std::string o(ev[k].options, strnlen(ev[k].options, sizeof ev[k].options));
            if (!o.empty())
                line += " \"" + o + "\"";
            opt("{ " + line + " }");
        }

        const fm::mstudioanimtag_t* tag =
            m.At<fm::mstudioanimtag_t>(&s, s.animtagindex, s.numanimtags);
        for (int k = 0; tag && k < s.numanimtags; ++k)
            opt("animtag \"" + std::string(m.Str(&tag[k], tag[k].sztagindex)) + "\" " +
                F(tag[k].cycle));

        const fm::mstudioactivitymodifier_t* am = m.At<fm::mstudioactivitymodifier_t>(
            &s, s.activitymodifierindex, s.numactivitymodifiers);
        for (int k = 0; am && k < s.numactivitymodifiers; ++k)
            opt("activitymodifier \"" + std::string(m.Str(&am[k], am[k].sznameindex)) + "\"");

        if (s.keyvaluesize > 0) {
            const char* kv = m.At<char>(&s, s.keyvalueindex, s.keyvaluesize);
            const std::string text =
                kv ? KeyValuesBody(std::string(kv, strnlen(kv, s.keyvaluesize))) : std::string();
            if (!text.empty())
                opt("keyvalues { " + text + " }");
        }

        if (s.localentrynode || s.localexitnode) {
            const std::string from = pick(nodes, s.localentrynode - 1);
            const std::string to = pick(nodes, s.localexitnode - 1);
            if (s.localentrynode == s.localexitnode)
                opt("node \"" + from + "\"");
            else
                opt(std::string(s.nodeflags & 1 ? "rtransition" : "transition") + " \"" + from +
                    "\" \"" + to + "\"");
        }

        // a weightlist rides on blend animation 0, which is where the sequence's
        // own array came from
        const float* w = m.At<float>(&s, s.weightlistindex, h.numbones);
        if (w && !weights.DefaultApplies()) {
            const std::string wl = weights.NameFor(std::vector<float>(w, w + h.numbones));
            if (!wl.empty())
                opt("weightlist \"" + wl + "\"");
        }

        q.Line("}");
    }
}

} // namespace mdldecompiler
