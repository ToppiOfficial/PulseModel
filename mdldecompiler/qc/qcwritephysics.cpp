// qcwritephysics.cpp - the collision commands of the .qc.

#include "qc/qcwriter.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "assets/dmxwrite.h"
#include "read/mdlread.h"

namespace mdldecompiler {

// $physicsmodel. The hulls go out as a DMX collision mesh beside the render
// meshes; everything else round-trips out of the .phy's text tail.
void WritePhysics(Qc& q, const Mdl& m, const std::string& mdlPath, const std::string& dir) {
    const std::vector<PhySection> secs = ReadPhy(mdlPath);
    std::vector<const PhySection*> solids;
    std::vector<const PhySection*> collisionText;
    const PhySection* edit = nullptr;
    for (const PhySection& s : secs) {
        if (s.name == "solid")
            solids.push_back(&s);
        else if (s.name == "editparams")
            edit = &s;
        else if (s.name != "ragdollconstraint" && s.name != "collisionrules" &&
                 s.name != "animatedfriction")
            collisionText.push_back(&s);
    }
    if (solids.empty())
        return;
    auto solidName = [&](int i) {
        return (i >= 0 && static_cast<size_t>(i) < solids.size()) ? solids[i]->Get("name")
                                                                  : std::string();
    };

    std::printf("\nphysics:\n");
    const std::string meshName = BaseName(StripExt(mdlPath)) + "_physics";
    const PhysicsMeshInfo phys = WritePhysicsMesh(m, mdlPath, dir, meshName);

    const bool concave = phys.concave || (edit && edit->Get("concave") == "1");
    q.Blank();
    // stock splits the command by archetype: several solids is a ragdoll
    if (g_studiomdl) {
        q.Line((solids.size() > 1 ? "$collisionjoints \"" : "$collisionmodel \"") +
               MeshFile(meshName) + "\"");
        q.Line("{");
    } else {
        q.Line("$physicsmodel {");
    }
    if (!phys.written)
        q.Line("    // the .phy's hulls could not be read - this file has to be supplied");
    if (g_studiomdl) {
        if (concave)
            q.Line("    $concave");
    } else {
        // importtype perjoint is the default; concave is the only thing that
        // still needs a block
        const std::string shape = "    $physicsshape fromfile \"" + MeshFile(meshName) + "\"";
        if (!concave) {
            q.Line(shape);
        } else {
            q.Line(shape + " {");
            q.Line("        concave");
            q.Line("    }");
        }
        q.Blank();
    }

    const float totalmass = edit ? edit->Getf("totalmass", 1.0f) : 1.0f;
    q.Line(totalmass < 0.0f ? "    $automass" : "    $mass " + F(totalmass));

    // The model-wide values are whatever body 0 got; a body that differs gets a
    // $physicsmarkup below. A differing rotdamping may be the compiler's own
    // long-body adjustment rather than something authored - restating it as
    // markup reproduces it either way, since markup is applied last.
    q.Line("    $damping " + F(solids[0]->Getf("damping")));
    q.Line("    $rotdamping " + F(solids[0]->Getf("rotdamping")));
    q.Line("    $inertia " + F(solids[0]->Getf("inertia")));
    if (solids[0]->Find("drag"))
        q.Line("    $drag " + F(solids[0]->Getf("drag")));

    for (const PhySection& s : secs)
        if (s.name == "collisionrules" && s.Get("selfcollisions") == "0")
            q.Line("    $noselfcollisions");

    if (edit && !edit->Get("rootname").empty()) {
        q.Blank();
        q.Line("    $rootbone \"" + edit->Get("rootname") + "\"");
    }

    // Everything per-joint is grouped under the bone it belongs to - markup,
    // constraints, then the pairs it opens - rather than one run per command.
    // A ragdoll is read and edited bone by bone.
    std::vector<std::string> order;
    std::map<std::string, std::vector<std::string>> byBone;
    for (const PhySection* s : solids)
        order.push_back(s->Get("name"));
    auto add = [&](const std::string& bone, std::string line) {
        if (byBone.find(bone) == byBone.end() &&
            std::find(order.begin(), order.end(), bone) == order.end())
            order.push_back(bone);
        byBone[bone].push_back(std::move(line));
    };

    for (const PhySection* s : solids) {
        std::vector<std::string> lines;
        static const char* kPer[] = {"massbias", "inertia", "damping", "rotdamping"};
        for (const char* k : kPer) {
            const std::string* v = s->Find(k);
            // massbias is only written when it is not 1, so its presence alone
            // is the signal; the rest are always written and have to be compared
            if (!v || (std::strcmp(k, "massbias") != 0 &&
                       s->Getf(k) == solids[0]->Getf(k)))
                continue;
            lines.push_back(std::string(k) + " " + F(s->Getf(k)));
        }
        // one command per value, no block - stock spells it $joint<field>
        for (const std::string& l : lines) {
            const size_t sp = l.find(' ');
            add(s->Get("name"),
                g_studiomdl
                    ? "    $joint" + l.substr(0, sp) + " \"" + s->Get("name") + "\"" + l.substr(sp)
                    : "    $physicsmarkup \"" + s->Get("name") + "\" " + l);
        }
    }

    // "a,b" = the bone b was merged into a
    if (edit)
        for (const auto& kv : edit->kv) {
            if (kv.first != "jointmerge")
                continue;
            const size_t comma = kv.second.find(',');
            if (comma == std::string::npos)
                continue;
            add(kv.second.substr(comma + 1),
                g_studiomdl ? "    $jointmerge \"" + kv.second.substr(0, comma) + "\" \"" +
                                  kv.second.substr(comma + 1) + "\""
                            : "    $physicsmarkup \"" + kv.second.substr(comma + 1) +
                                  "\" mergeinto \"" + kv.second.substr(0, comma) + "\"");
        }

    static const char* kAxis[3][4] = {{"x", "xmin", "xmax", "xfriction"},
                                      {"y", "ymin", "ymax", "yfriction"},
                                      {"z", "zmin", "zmax", "zfriction"}};
    for (const PhySection& s : secs) {
        if (s.name != "ragdollconstraint")
            continue;
        const std::string joint = solidName(std::atoi(s.Get("child").c_str()));
        // stock reads the limits from the args either way, so `limit` always reproduces the stored
        // pair - free/fixed are only spelling. It stores a fifth of the friction written here.
        if (g_studiomdl) {
            for (const auto& a : kAxis)
                add(joint, "    $jointconstrain \"" + joint + "\" " + a[0] + " limit " +
                               F(s.Getf(a[1])) + " " + F(s.Getf(a[2])) + " " +
                               F(s.Getf(a[3]) * 5.0f));
            continue;
        }
        for (const auto& a : kAxis) {
            const float lo = s.Getf(a[1]), hi = s.Getf(a[2]), fr = s.Getf(a[3]);
            // an axis the script never named was zero-filled, which is exactly
            // what `fixed` writes - so it comes back as fixed
            const bool fixed = lo == 0.0f && hi == 0.0f && fr == 0.0f;
            std::string line = "    $physicsjoint \"" + joint + "\" " + a[0];
            if (lo == -360.0f && hi == 360.0f)
                line += " free";
            else if (fixed)
                line += " fixed";
            else
                line += " limit " + F(lo) + " " + F(hi);
            // a fixed axis zeroes its own friction, and an omitted one is 1 -
            // so anything else has to be written out as the trailing number
            if (!fixed && fr != 1.0f)
                line += " " + F(fr);
            add(joint, line);
        }
    }

    // cosmetic: emit the groups in skeleton order, root before its children
    const std::vector<std::string> boneNames = BoneNames(m);
    auto boneIndex = [&](const std::string& n) {
        const auto it = std::find(boneNames.begin(), boneNames.end(), n);
        return static_cast<size_t>(it - boneNames.begin());
    };
    std::stable_sort(order.begin(), order.end(),
                     [&](const std::string& a, const std::string& b) {
                         return boneIndex(a) < boneIndex(b);
                     });

    for (const std::string& bone : order) {
        const auto it = byBone.find(bone);
        if (it == byBone.end())
            continue;
        q.Blank();
        for (const std::string& l : it->second)
            q.Line(l);
    }

    // the pairs name two bones each, so they belong to neither group - they run
    // as one list after them
    bool anyPair = false;
    for (const PhySection& s : secs) {
        if (s.name != "collisionrules")
            continue;
        for (const auto& kv : s.kv) {
            if (kv.first != "collisionpair")
                continue;
            const size_t comma = kv.second.find(',');
            if (comma == std::string::npos)
                continue;
            if (!anyPair) {
                q.Blank();
                anyPair = true;
            }
            q.Line(std::string(g_studiomdl ? "    $jointcollide \"" : "    $physicscollide \"") +
                   solidName(std::atoi(kv.second.c_str())) + "\" \"" +
                   solidName(std::atoi(kv.second.c_str() + comma + 1)) + "\"");
        }
    }
    if (anyPair || !byBone.empty())
        q.Blank();

    for (const PhySection& s : secs)
        if (s.name == "animatedfriction")
            q.Line("    $animatedfriction " +
                   std::to_string(static_cast<int>(s.Getf("animfrictionmin"))) + " " +
                   std::to_string(static_cast<int>(s.Getf("animfrictionmax"))) + " " +
                   F(s.Getf("animfrictiontimein")) + " " + F(s.Getf("animfrictiontimeout")) + " " +
                   F(s.Getf("animfrictiontimehold")));

    q.Line("}");

    if (!collisionText.empty()) {
        q.Blank();
        q.Line("$collisiontext {");
        for (const PhySection* section : collisionText)
            EmitKeyValues(q, section->raw, "    ", true);
        q.Line("}");
    }
}

} // namespace mdldecompiler
