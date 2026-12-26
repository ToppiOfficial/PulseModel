// qcwriteflex.cpp - eyes, eyelids, flex controllers and rules of the .qc.

#include "qc/qcwriter.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "assets/flexrig.h"
#include "read/mdlread.h"

namespace mdldecompiler {

// The .dmx holding the face model's morphs - what dmxeyelid loads deltas from.
// A model with eyeballs wins over one with morphs only.
std::string FaceMesh(const Mdl& m, const std::vector<std::vector<std::string>>& names) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    std::string firstMorph;
    for (size_t i = 0; parts && i < names.size(); ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (size_t j = 0; models && j < names[i].size(); ++j) {
            if (names[i][j].empty() || !ModelHasFlexes(m, models[j]))
                continue;
            if (models[j].numeyeballs > 0)
                return MeshFile(names[i][j]);
            if (firstMorph.empty())
                firstMorph = MeshFile(names[i][j]);
        }
    }
    return firstMorph;
}

// The .dmx files $datamodelflexes imports: the face mesh, then each mesh with rig shapes
// none of the earlier ones hold.
std::vector<std::string> RigMeshes(const Mdl& m, const FlexRig& rig,
                                   const std::vector<std::vector<std::string>>& names) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobodyparts_t* parts =
        m.At<fm::mstudiobodyparts_t>(m.buf.data(), h.bodypartindex, h.numbodyparts);
    const std::string face = FaceMesh(m, names);

    std::vector<std::pair<std::string, std::set<int>>> meshDescs;
    for (size_t i = 0; parts && i < names.size(); ++i) {
        const fm::mstudiomodel_t* models =
            m.At<fm::mstudiomodel_t>(&parts[i], parts[i].modelindex, parts[i].nummodels);
        for (size_t j = 0; models && j < names[i].size(); ++j) {
            if (names[i][j].empty())
                continue;

            std::set<int> descs;
            const fm::mstudiomesh_t* meshes =
                m.At<fm::mstudiomesh_t>(&models[j], models[j].meshindex, models[j].nummeshes);
            for (int k = 0; meshes && k < models[j].nummeshes; ++k) {
                const fm::mstudioflex_t* flexes =
                    m.At<fm::mstudioflex_t>(&meshes[k], meshes[k].flexindex, meshes[k].numflexes);
                for (int n = 0; flexes && n < meshes[k].numflexes; ++n) {
                    if (rig.descs.count(flexes[n].flexdesc))
                        descs.insert(flexes[n].flexdesc);
                    if (flexes[n].flexpair > 0 && rig.descs.count(flexes[n].flexpair))
                        descs.insert(flexes[n].flexpair);
                }
            }

            const std::string file = MeshFile(names[i][j]);
            meshDescs.insert(file == face ? meshDescs.begin() : meshDescs.end(),
                             {file, std::move(descs)});
        }
    }

    std::vector<std::string> out;
    std::set<int> held;
    for (const auto& [file, descs] : meshDescs) {
        const size_t before = held.size();
        held.insert(descs.begin(), descs.end());
        if (held.size() > before)
            out.push_back(file);
    }
    return out;
}

// `faceMesh` is the .dmx the lid deltas were written into - dmxeyelid names it.
void WriteEyes(Qc& q, const Mdl& m, const std::string& faceMesh) {
    std::vector<EyeballRef> eyes = GatherEyeballs(m);
    if (eyes.empty())
        return;
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    const std::vector<std::string> boneNames = BoneNames(m);
    const std::vector<std::string> descs = FlexDescNames(m);
    auto pick = [](const std::vector<std::string>& v, int32_t i) {
        return (i >= 0 && static_cast<size_t>(i) < v.size()) ? v[i] : std::string();
    };

    // org is bone space; the script wrote it in the source's own space, so push
    // it back out through the bone (SetupEyeballs' VectorITransform, inverted).
    for (EyeballRef& r : eyes) {
        r.origin = r.e->org;
        if (bones && r.e->bone >= 0 && r.e->bone < h.numbones)
            r.origin = pm::VectorITransform(r.e->org, bones[r.e->bone].poseToBone);
    }

    // No name survives the compile, and both $eyeball and $eyelid need one.
    // Default to an ordinal; only a clean two-eye pair sitting on opposite
    // sides earns a side name. Script X becomes model Y under the default +90
    // yaw, so negative X is the model's right.
    const bool sided = eyes.size() == 2 && eyes[0].origin.x * eyes[1].origin.x < 0.0f;
    for (size_t i = 0; i < eyes.size(); ++i)
        eyes[i].name = sided ? (eyes[i].origin.x < 0.0f ? "right_eye" : "left_eye")
                             : "eyeball_" + std::to_string(i);

    q.Blank();
    for (const EyeballRef& r : eyes) {
        // stock: eyeball <name> <bone> <x y z> <material> <diameter> <angle>
        // <iris material, read and discarded> <pupil scale>
        if (g_studiomdl) {
            q.Line("eyeball \"" + r.name + "\" \"" + pick(boneNames, r.e->bone) + "\" " +
                   V3(r.origin) + " \"" + BaseName(r.material) + "\" " + F(r.e->radius * 2.0f) +
                   " " + F(std::atan(r.e->zoffset) * pm::kRad2Deg) + " \"iris_unused\" " +
                   F(r.e->iris_scale != 0.0f ? 1.0f / r.e->iris_scale : 1.0f));
            continue;
        }
        std::string line = "$eyeball \"" + r.name + "\" bone \"" + pick(boneNames, r.e->bone) +
                           "\" origin " + V3(r.origin) + " diameter " + F(r.e->radius * 2.0f) +
                           " angle " + F(std::atan(r.e->zoffset) * pm::kRad2Deg);
        if (r.e->iris_scale != 0.0f)
            line += " pupilscale " + F(1.0f / r.e->iris_scale);
        q.Line(line + " material \"" + BaseName(r.material) + "\"");
    }

    // Which lid poses carry vertex data, per lid flexdesc, and whether the file
    // splits them stereo (one desc pair for both eyes, the DMX form) or mono
    // (one desc per eye, what every VTA-era v44-48 model has).
    const std::set<int> lids = LidDescs(m);
    std::map<int, int> lidSlots; // flexdesc -> bitmask of poses with vertex data
    bool lidStereo = false;
    ForEachFlex(m, [&](const fm::mstudioflex_t& fx) {
        if (!lids.count(fx.flexdesc))
            return;
        lidSlots[fx.flexdesc] |= 1 << LidSlot(fx);
        lidStereo = lidStereo || fx.flexpair > 0;
    });
    auto slotsOf = [&](int32_t d) {
        const auto it = lidSlots.find(d);
        return it == lidSlots.end() ? 0 : it->second;
    };

    bool noted = false;
    for (int upper = 1; upper >= 0; --upper) {
        const std::string type = upper ? "upper" : "lower";
        auto lidDesc = [&](const EyeballRef& r) {
            return upper ? r.e->upperlidflexdesc : r.e->lowerlidflexdesc;
        };
        // The lid poses share a desc, so each is named per slot; a slot with no
        // vertex data (the VTA neutral is usually the base frame) writes "-".
        auto poses = [&](const EyeballRef& r, const std::string& base, int have) {
            const float* target = upper ? r.e->uppertarget : r.e->lowertarget;
            std::string s;
            for (int i = 0; i < 3; ++i)
                s += std::string(" ") + kLidSlot[i] + " " +
                     (((have >> i) & 1) ? "\"" + LidDeltaName(base, i) + "\"" : "-") + " " +
                     F(target[i]);
            return s;
        };
        auto blank = [&] {
            if (!noted) {
                q.Blank();
                noted = true;
            }
        };
        // stock takes ONE delta per slot and splits it L/R by balance, so both
        // eyes ride one command and the deltas are the merged per-lid ones
        // dmxwrite wrote. It creates its own flexdescs (upper_left, ...), so a
        // model whose lid descs are named otherwise loses the rules fetching them.
        if (g_studiomdl) {
            std::vector<const EyeballRef*> lidded;
            for (const EyeballRef& r : eyes)
                if (slotsOf(lidDesc(r))) lidded.push_back(&r);

            // Mono lids on a single eye: the pair form would give a second eye these lids too.
            // Stock dmxeyelid has no form for it, `eyeball` is mdlcompiler's.
            if (!lidStereo && lidded.size() == 1 && !faceMesh.empty()) {
                const EyeballRef& r = *lidded[0];
                const float* target = upper ? r.e->uppertarget : r.e->lowertarget;
                std::string body;
                for (int i = 0; i < 3; ++i)
                    body += std::string(" ") + kLidSlot[i] + " \"" + LidDeltaName(type, i) + "\" " +
                            F(target[i]);
                blank();
                q.Line("// one-eyed lid: mdlcompiler only, stock dmxeyelid needs a right and a left eye");
                q.Line("dmxeyelid " + type + " \"" + faceMesh + "\"" + body + " flexdesc \"" +
                       pick(descs, lidDesc(r)) + "\" eyeball \"" + r.name + "\"");
                continue;
            }

            const EyeballRef* side[2] = {nullptr, nullptr}; // [0] left, [1] right
            for (const EyeballRef& r : eyes)
                if (const int s = r.origin.x < 0.0f ? 1 : 0; !side[s])
                    side[s] = &r;
            if (!side[0] || !side[1] || faceMesh.empty() ||
                (!slotsOf(lidDesc(*side[0])) && !slotsOf(lidDesc(*side[1]))))
                continue;
            const float* lt = upper ? side[0]->e->uppertarget : side[0]->e->lowertarget;
            const float* rt = upper ? side[1]->e->uppertarget : side[1]->e->lowertarget;
            std::string body;
            // one target per slot, so the two eyes' windows meet in the middle
            for (int i = 0; i < 3; ++i)
                body += std::string(" ") + kLidSlot[i] + " \"" + LidDeltaName(type, i) + "\" " +
                        F(0.5f * (lt[i] + rt[i]));
            blank();
            q.Line("dmxeyelid " + type + " \"" + faceMesh + "\"" + body + " righteyeball \"" +
                   side[1]->name + "\" lefteyeball \"" + side[0]->name + "\"");
            continue;
        }

        if (lidStereo) {
            // one command for both eyes; pair them by which side's flexdesc
            // each eyeball's lid base points at
            const EyeballRef* side[2] = {nullptr, nullptr}; // [0] left, [1] right
            for (const EyeballRef& r : eyes) {
                const std::string n = pick(descs, lidDesc(r));
                int s = -1; // unauthored lids got the shared "dummy_eyelid" desc
                if (n.size() >= 6 && n.compare(n.size() - 6, 6, "_right") == 0)
                    s = 1;
                else if (n.size() >= 5 && n.compare(n.size() - 5, 5, "_left") == 0)
                    s = 0;
                if (s >= 0 && !side[s])
                    side[s] = &r;
            }
            if (!side[0] || !side[1])
                continue;
            // the split's flexdesc is the LEFT desc, so that is what the deltas
            // were written under
            const std::string base = pick(descs, lidDesc(*side[0]));
            blank();
            q.Line("$eyelid " + type + poses(*side[1], base, slotsOf(lidDesc(*side[0]))) +
                   " righteyeball \"" + side[1]->name + "\" lefteyeball \"" + side[0]->name +
                   "\"");
        } else {
            for (const EyeballRef& r : eyes) {
                const int have = slotsOf(lidDesc(r));
                if (!have)
                    continue;
                const std::string base = pick(descs, lidDesc(r));
                blank();
                q.Line("$eyelid " + type + " flexdesc \"" + base + "\"" + poses(r, base, have) +
                       " eyeball \"" + r.name + "\"");
            }
        }
    }
}

// One partial expression plus the precedence of its top operator, so the
// rebuild only parenthesizes where it changes meaning.
struct Expr {
    std::string s;
    int prec; // 1 = +-, 2 = */, 3 = atom
};

// RPN op stream -> the infix text a flex rule takes. For stock QC (allowCombo) the
// combination ops are expanded to the min/max arithmetic the engine evaluates them
// to: COMBO as a product, DOMINATE as * (1 - product), 2-way/n-way/eyelid to their
// remap. Off for -newcommands, where they import via the DMX rig ($datamodelflexes).
static bool RebuildExpr(const fm::mstudioflexop_t* ops, int n, const std::vector<std::string>& ctrls,
                 const std::vector<std::string>& descs, std::string& out, bool allowCombo,
                 const fm::mstudioflexcontroller_t* fc, int nfc) {
    std::vector<Expr> st;
    auto name = [](const std::vector<std::string>& v, int32_t i) {
        return (i >= 0 && static_cast<size_t>(i) < v.size()) ? v[i] : std::string("?");
    };
    // RemapValClamped(ctrl, min, max, 0, 1) - the engine's per-controller normalize.
    auto remap01 = [&](int32_t idx) {
        const std::string nm = name(ctrls, idx);
        const float lo = (fc && idx >= 0 && idx < nfc) ? fc[idx].min : 0.0f;
        const float hi = (fc && idx >= 0 && idx < nfc) ? fc[idx].max : 1.0f;
        return "min(max((" + nm + " - " + F(lo) + ") / (" + F(hi) + " - " + F(lo) + "), 0), 1)";
    };
    auto bin = [&](const char* sym, int prec) {
        if (st.size() < 2)
            return false;
        const Expr b = st.back();
        st.pop_back();
        const Expr a = st.back();
        st.pop_back();
        st.push_back({(a.prec < prec ? "(" + a.s + ")" : a.s) + " " + sym + " " +
                          (b.prec <= prec ? "(" + b.s + ")" : b.s),
                      prec});
        return true;
    };
    auto fn = [&](const char* sym) {
        if (st.size() < 2)
            return false;
        const Expr b = st.back();
        st.pop_back();
        const Expr a = st.back();
        st.pop_back();
        st.push_back({std::string(sym) + "(" + a.s + ", " + b.s + ")", 3});
        return true;
    };

    for (int i = 0; i < n; ++i) {
        bool ok = true;
        switch (ops[i].op) {
            // a bare leading '-' lexes as subtraction, so a negative constant
            // is parenthesized to put it after '(' where it reads as unary
            case fm::STUDIO_CONST: {
                const std::string v = F(ops[i].d.value);
                st.push_back({v[0] == '-' ? "(" + v + ")" : v, 3});
                break;
            }
            case fm::STUDIO_FETCH1: st.push_back({name(ctrls, ops[i].d.index), 3}); break;
            case fm::STUDIO_FETCH2: st.push_back({"%" + name(descs, ops[i].d.index), 3}); break;
            case fm::STUDIO_ADD: ok = bin("+", 1); break;
            case fm::STUDIO_SUB: ok = bin("-", 1); break;
            case fm::STUDIO_MUL: ok = bin("*", 2); break;
            case fm::STUDIO_DIV: ok = bin("/", 2); break;
            case fm::STUDIO_MAX: ok = fn("max"); break;
            case fm::STUDIO_MIN: ok = fn("min"); break;
            case fm::STUDIO_NEG:
                if (st.empty())
                    return false;
                // always wrapped: the lexer only reads '-' as unary after "(+-*/,"
                st.back() = {"(-" + st.back().s + ")", 3};
                break;
            // Pure fetch/const combos only: a 2way/nway/eyelid operand returned false above.
            case fm::STUDIO_COMBO: {
                const int cnt = ops[i].d.index;
                if (!allowCombo || cnt < 1 || static_cast<int>(st.size()) < cnt)
                    return false;
                std::string p;
                for (size_t t = st.size() - cnt; t < st.size(); ++t)
                    p += (p.empty() ? "" : " * ") + (st[t].prec < 2 ? "(" + st[t].s + ")" : st[t].s);
                st.erase(st.end() - cnt, st.end());
                st.push_back({p, 2});
                break;
            }
            case fm::STUDIO_DOMINATE: {
                const int cnt = ops[i].d.index;
                if (!allowCombo || cnt < 1 || static_cast<int>(st.size()) < cnt + 1)
                    return false;
                std::string p;
                for (size_t t = st.size() - cnt; t < st.size(); ++t)
                    p += (p.empty() ? "" : " * ") + (st[t].prec < 2 ? "(" + st[t].s + ")" : st[t].s);
                st.erase(st.end() - cnt, st.end());
                const Expr acc = st.back();
                st.pop_back();
                st.push_back({(acc.prec < 2 ? "(" + acc.s + ")" : acc.s) + " * (1 - " + p + ")", 2});
                break;
            }
            // 2-way slider halves: RemapValClamped(ctrl, -/+, 0/1) = min(max(+-ctrl,0),1)
            case fm::STUDIO_2WAY_0:
            case fm::STUDIO_2WAY_1: {
                if (!allowCombo)
                    return false;
                const std::string c = name(ctrls, ops[i].d.index);
                const std::string s = ops[i].op == fm::STUDIO_2WAY_0 ? "-" + c : c;
                st.push_back({"min(max(" + s + ", 0), 1)", 3});
                break;
            }
            // eyelid: 3 preceding CONSTs are [i-3] EyesUpDown, [i-2] Blink (unused),
            // [i-1] CloseLid controller indices; d.index is the CloseLidV multi. The
            // min(1, 1 -/+ up) reproduces the engine's EyeUpDown sign branch exactly.
            case fm::STUDIO_DME_LOWER_EYELID:
            case fm::STUDIO_DME_UPPER_EYELID: {
                if (!allowCombo || i < 3 || st.size() < 3 || ops[i - 1].op != fm::STUDIO_CONST ||
                    ops[i - 3].op != fm::STUDIO_CONST)
                    return false;
                const bool upper = ops[i].op == fm::STUDIO_DME_UPPER_EYELID;
                const std::string closeLidV = remap01(ops[i].d.index);
                const std::string closeLid = remap01(static_cast<int32_t>(ops[i - 1].d.value));
                const std::string lidV = upper ? closeLidV : "(1 - " + closeLidV + ")";
                const int32_t upIdx = static_cast<int32_t>(ops[i - 3].d.value);
                std::string s = lidV + " * " + closeLid;
                if (upIdx >= 0) {
                    const std::string up = "(-1 + 2 * " + remap01(upIdx) + ")";
                    s = "min(1, (1 " + std::string(upper ? "+ " : "- ") + up + ")) * " + s;
                }
                st.erase(st.end() - 3, st.end());
                st.push_back({s, 2});
                break;
            }
            // n-way envelope: 4 preceding CONSTs are the ramp x/y/z/w, [i-1] the
            // selector controller index, d.index the driven one. Expands to the
            // engine's piecewise remap of the selector, scaled by the driven value.
            case fm::STUDIO_NWAY: {
                if (!allowCombo || i < 5 || st.size() < 5)
                    return false;
                for (int t = 1; t <= 5; ++t)
                    if (ops[i - t].op != fm::STUDIO_CONST)
                        return false;
                const std::string x = F(ops[i - 5].d.value), y = F(ops[i - 4].d.value);
                const std::string z = F(ops[i - 3].d.value), w = F(ops[i - 2].d.value);
                const std::string v = name(ctrls, static_cast<int32_t>(ops[i - 1].d.value));
                const std::string drv = name(ctrls, ops[i].d.index);
                const std::string env =
                    "((min(1, (-min(0, (" + x + " - " + v + ")))) * min(1, (-min(0, (" + v +
                    " - " + y + "))))) * min(max((" + v + " - " + x + ") / (" + y + " - " + x +
                    "), 0), 1)) + (-(min(1, (-min(0, (" + v + " - " + y + ")))) - 1) * -(min(1, "
                    "(-min(0, (" + z + " - " + v + ")))) - 1)) + ((min(1, (-min(0, (" + z + " - " +
                    v + ")))) * min(1, (-min(0, (" + v + " - " + w + "))))) * (1 - (min(max((" + v +
                    " - " + z + ") / (" + w + " - " + z + "), 0), 1))))";
                st.erase(st.end() - 5, st.end());
                st.push_back({"((" + env + ") * (" + drv + "))", 3});
                break;
            }
            default: return false; // unknown op
        }
        if (!ok)
            return false;
    }
    if (st.size() != 1)
        return false;
    out = st.front().s;
    return true;
}

void WriteFlexes(Qc& q, const Mdl& m, const FlexRig& rig,
                 const std::vector<std::string>& rigMeshes) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioflexcontroller_t* fc =
        m.At<fm::mstudioflexcontroller_t>(m.buf.data(), h.flexcontrollerindex, h.numflexcontrollers);

    // The combination rig went back into the mesh .dmx, so the controllers and
    // rules it rebuilds are imported rather than written out again here.
    // Stock QC never imports the DMX combination operator: it writes noautodmxrules
    // plus explicit controllers/rules (eyelid and 2-way spelled as min/max). Only
    // -newcommands imports via $datamodelflexes.
    const bool importRig = !rig.empty() && !rigMeshes.empty() && !g_studiomdl;
    if (importRig) {
        q.Blank();
        for (const std::string& mesh : rigMeshes)
            q.Line("$datamodelflexes \"" + mesh +
                   "\" flexcontroller flexcorrective flexdominator");
        q.Line("// " + std::to_string(rig.correctives.size()) + " correctives and " +
               std::to_string(rig.dominations.size()) +
               " domination rules, rebuilt from the flex rules into " +
               (rigMeshes.size() > 1 ? "those files" : "that file"));
        if (rig.domMismatch)
            q.Line("// " + std::to_string(rig.domMismatch) +
                   " correctives get a different dominator set than the model had - the rules "
                   "are\n// per-combination, and one written against a subset also hits its "
                   "supersets");
    }

    std::vector<std::string> ctrls;
    if (fc && h.numflexcontrollers > 0) {
        q.Blank();
        for (int i = 0; i < h.numflexcontrollers; ++i) {
            ctrls.push_back(m.Str(&fc[i], fc[i].sznameindex));
            if (importRig && rig.controllers.count(i))
                continue; // the imported controls recreate this one
            std::string line = (g_studiomdl ? "flexcontroller " : "$flexcontroller ") +
                               std::string(m.Str(&fc[i], fc[i].sztypeindex));
            if (fc[i].min != 0.0f || fc[i].max != 1.0f)
                line += " range " + F(fc[i].min) + " " + F(fc[i].max);
            q.Line(line + " \"" + ctrls.back() + "\"");
        }
    }

    const std::vector<std::string> descs = FlexDescNames(m);
    const fm::mstudioflexdesc_t* fd =
        m.At<fm::mstudioflexdesc_t>(m.buf.data(), h.flexdescindex, h.numflexdesc);
    int renamed = 0;
    for (int i = 0; fd && i < h.numflexdesc; ++i)
        renamed += (descs[i] != m.Str(&fd[i], fd[i].szFACSindex));
    if (renamed) {
        q.Blank();
        q.Line("// " + std::to_string(renamed) + " of " + std::to_string(h.numflexdesc) +
               " flex names were junk, duplicated or not spellable in a rule - renamed flex<index>, "
               "real names are lost");
    }

    // A stereo flexpair is written as one merged delta; the compiler recreates
    // <base>L/<base>R only if it knows the delta is stereo. The rig re-marks
    // operator-driven ones, so flag only the pairs it does not - a hand-authored
    // pair whose L/R halves the flex rules drive directly (alyx's FACS AUs).
    if (!g_studiomdl) {
        std::set<std::string> rigSplits;
        for (const RigControl& c : rig.controls)
            if (c.stereo) rigSplits.insert(c.name);
        for (const RigCorrective& cor : rig.correctives)
            rigSplits.insert(cor.delta);
        std::vector<std::string> splits;
        std::set<std::string> seen;
        ForEachFlex(m, [&](const fm::mstudioflex_t& fx) {
            if (fx.flexpair <= 0)
                return;
            const size_t d = fx.flexdesc, p = fx.flexpair;
            std::string base;
            bool one = false;
            if (d < descs.size() && p < descs.size() &&
                StereoBase(descs[d], descs[p], base, one) && !rigSplits.count(base) &&
                seen.insert(base).second)
                splits.push_back(base);
        });
        if (!splits.empty()) {
            q.Blank();
            for (const std::string& s : splits)
                q.Line("$morphsplitstereo \"" + s + "\"");
        }
    }

    const fm::mstudiomouth_t* mouths =
        m.At<fm::mstudiomouth_t>(m.buf.data(), h.mouthindex, h.nummouths);
    if (mouths && h.nummouths > 0) {
        const std::vector<std::string> bones = BoneNames(m);
        q.Blank();
        for (int i = 0; i < h.nummouths; ++i) {
            // the mouth's flexdesc was added under the controller name it was written with
            const std::string ctrl =
                (mouths[i].flexdesc >= 0 && static_cast<size_t>(mouths[i].flexdesc) < descs.size())
                    ? descs[mouths[i].flexdesc]
                    : std::string();
            const std::string bone =
                (mouths[i].bone >= 0 && static_cast<size_t>(mouths[i].bone) < bones.size())
                    ? bones[mouths[i].bone]
                    : std::string();
            // stock takes the mouth's own index first
            q.Line(g_studiomdl ? "mouth " + std::to_string(i) + " \"" + ctrl + "\" \"" + bone +
                                     "\" " + V3(mouths[i].forward)
                               : "$mouth \"" + ctrl + "\" \"" + bone + "\" " +
                                     V3(mouths[i].forward));
        }
    }

    const fm::mstudioflexrule_t* rules =
        m.At<fm::mstudioflexrule_t>(m.buf.data(), h.flexruleindex, h.numflexrules);
    if (!rules || h.numflexrules <= 0)
        return;

    // A desc no morph drives and no face markup created exists only because a
    // rule names it - as its result or as a %fetch operand. $flexrule needs the
    // desc to already be there, so those are reserved with $flexlocalvar.
    const std::vector<bool> geo = DescHasGeometry(m);
    std::vector<std::string> localvars;
    std::set<int> seenVar;
    auto reserve = [&](int d) {
        if (d < 0 || d >= h.numflexdesc || geo[d] || !seenVar.insert(d).second)
            return;
        localvars.push_back(descs[d]);
    };
    for (int i = 0; i < h.numflexrules; ++i) {
        reserve(rules[i].flex);
        const fm::mstudioflexop_t* ops =
            m.At<fm::mstudioflexop_t>(&rules[i], rules[i].opindex, rules[i].numops);
        for (int k = 0; ops && k < rules[i].numops; ++k)
            if (ops[k].op == fm::STUDIO_FETCH2)
                reserve(ops[k].d.index);
    }
    if (!localvars.empty()) {
        q.Blank();
        for (const std::string& v : localvars)
            q.Line(g_studiomdl ? "localvar " + v : "$flexlocalvar \"" + v + "\"");
    }

    // A rule naming a desc the recompile cannot recreate goes out commented -
    // stock studiomdl tolerates a rule with no morph behind it, we do not, and
    // dropping the line would lose the rig for whoever reads the script.
    const std::vector<bool> reachable = DescIsReproducible(m, descs);
    auto known = [&](int32_t d) {
        return d >= 0 && static_cast<size_t>(d) < reachable.size() && reachable[d];
    };

    q.Blank();
    int skipped = 0, commented = 0, nonAscii = 0;
    for (int i = 0; i < h.numflexrules; ++i) {
        if (importRig && rig.descs.count(rules[i].flex))
            continue; // the imported rig rebuilds this one
        const fm::mstudioflexop_t* ops =
            m.At<fm::mstudioflexop_t>(&rules[i], rules[i].opindex, rules[i].numops);
        const std::string target =
            (rules[i].flex >= 0 && static_cast<size_t>(rules[i].flex) < descs.size())
                ? descs[rules[i].flex]
                : std::string();
        std::string expr;
        if (!ops || !RebuildExpr(ops, rules[i].numops, ctrls, descs, expr, g_studiomdl, fc,
                                 h.numflexcontrollers)) {
            ++skipped;
            continue;
        }
        bool ok = known(rules[i].flex);
        for (int k = 0; ok && k < rules[i].numops; ++k)
            if (ops[k].op == fm::STUDIO_FETCH2 && !known(ops[k].d.index))
                ok = false;
        commented += !ok;
        nonAscii += !IsAscii(target + expr);
        // stock spells the target as one %-prefixed token, not a quoted name
        q.Line((ok ? "" : "// ") + (g_studiomdl ? "%" + target + " = " + expr
                                                : "$flexrule \"" + target + "\" = " + expr));
    }
    if (nonAscii && g_studiomdl)
        q.Line("// " + std::to_string(nonAscii) + " of " + std::to_string(h.numflexrules) +
               " rules use non-ASCII names - mdlcompiler reads them, stock studiomdl does not");
    if (commented)
        q.Line("// " + std::to_string(commented) + " of " + std::to_string(h.numflexrules) +
               " rules name a morph whose real name was lost - commented out, they would not"
               "\n// compile. The expression is intact if you can work out what it drove.");
    if (skipped) {
        q.Line("// " + std::to_string(skipped) + " of " + std::to_string(h.numflexrules) +
               " flex rules use ops with no expression spelling");
        q.Line(importRig ? "// - they come back from the DMX rig via $datamodelflexes."
                         : "// - they did not rebuild and are lost.");
    }
}

} // namespace mdldecompiler
