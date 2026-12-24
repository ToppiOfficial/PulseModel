// applybones.cpp - bones, attachments, hitboxes, procedural bones and IK chains (scriptapply.h).

#include "script/scriptapply.h"

#include <cstdio>
#include <initializer_list>
#include <string>
#include <utility>

#include "script/dmxrig.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// Comma-join the categories a $datamodel* actually imports, for the load print.
std::string RigImportList(std::initializer_list<std::pair<bool, const char*>> opts) {
    std::string s;
    for (const std::pair<bool, const char*>& o : opts) {
        if (!o.first)
            continue;
        if (!s.empty())
            s += ", ";
        s += o.second;
    }
    return s;
}

// Imports the chosen markup categories of a rig DMX. Shared by both loaders.
bool ApplyDataModelJoints(ScriptState& c, int line, const std::string& file, bool jiggle, bool procedural,
                          bool hitboxes, bool attachments, const HitboxImport* hitboxImport) {
    const std::string resolved = WithDmxExtension(file);
    const std::string what = "joints (" + RigImportList({{jiggle, "jigglebones"},
                                                         {procedural, "proceduralbones"},
                                                         {hitboxes, "hitboxes"},
                                                         {attachments, "attachments"}}) + ")";
    std::string err;
    auto dm = LoadRigDmx(c, line, resolved, what);
    if (!dm)
        return false;
    if (!LoadDmxJoints(*dm, c.in, jiggle, procedural, hitboxes, attachments, &err, hitboxImport))
        return c.Fail(line, "$datamodeljoints \"" + file + "\": " + err);

    return true;
}

// Queues one attachment, filling a $declareattachment slot of its name. Shared by both loaders.
bool ApplyAttachment(ScriptState& c, ScriptState::PendingAttachment a) {
    // no bone -> the transform is model space, which is exactly what the
    // absolute flag means (kAttachIsAbsolute: "local is in model space").
    // Selectors are the exception: they derive a bone from the vertices.
    const bool byVerts =
        !a.flexgroups.empty() || !a.flexmorphs.empty() || !a.materials.empty();
    if (a.bone.empty() && !byVerts)
        a.type |= cm::kAttachIsAbsolute;

    // fill a $declareattachment slot of the same name in place so its pinned index holds; otherwise
    // append
    for (ScriptState::PendingAttachment& slot : c.attachments) {
        if (!slot.filled && _stricmp(slot.name.c_str(), a.name.c_str()) == 0) {
            slot = std::move(a);
            return true;
        }
    }

    c.attachments.push_back(std::move(a));
    return true;
}

// Shared by both loaders.
void ApplyDeclareAttachment(ScriptState& c, std::string name) {
    ScriptState::PendingAttachment a;
    a.name = std::move(name);
    // the bit never reaches the output - a slot is either replaced by its
    // definition or dropped, so `filled` is what the rest of the code tests
    a.type |= cm::kAttachIsDeclared;
    a.filled = false;
    c.attachments.push_back(std::move(a));
}

// Appends one $definebone. Shared by both loaders.
bool ApplyDefineBone(ScriptState& c, int line, cm::ImportBone ib) {
    c.in.importbones.push_back(std::move(ib));
    if (c.in.importbones.size() > static_cast<size_t>(pulse::limits::kMaxScriptBones))
        return c.Fail(line, "too many $definebone entries");
    return true;
}

// Markup commands share one entry per bone.
cm::BoneMarkup& FindOrAddMarkup(ScriptState& c, const std::string& name) {
    for (auto& bm : c.in.bonemarkups)
        if (_stricmp(bm.name.c_str(), name.c_str()) == 0)
            return bm;
    c.in.bonemarkups.push_back(cm::BoneMarkup{name});
    return c.in.bonemarkups.back();
}

// Adds one $realignbone edit to its bone. Shared by both loaders.
bool ApplyRealignBone(ScriptState& c, int line, const std::string& name, const cm::BoneRealignEdit& edit) {
    if (edit.affectChildren && !edit.hasOrigin && !edit.hasAngles)
        return c.Fail(line, "$realignbone: affectchildren requires origin or angles");

    cm::BoneMarkup& markup = FindOrAddMarkup(c, name);
    const bool manual = edit.hasOrigin || edit.hasAngles;
    if (!markup.realigns.empty()) {
        const cm::BoneRealignEdit& prev = markup.realigns.back();
        if (manual != (prev.hasOrigin || prev.hasAngles))
            return c.Fail(line, "$realignbone: \"" + name + "\" mixes automatic alignment "
                          "with origin/angles edits (line " + std::to_string(prev.line) + ")");
        if (!manual) markup.realigns.clear();
    }
    markup.noRealign = false;
    markup.realigns.push_back(edit);
    return true;
}

// stock studiomdl converts through DOUBLE (`verify_atof(token) * M_PI / 180.0f`). Rounding a float
// pi/180 instead is off by 1 ULP on values like 35 deg, and that lands in the .mdl.
float DegToRad(float deg) {
    return static_cast<float>(deg * 3.14159265358979323846 / 180.0);
}

// Only for values headed back through DegToRad - a sampled pose trigger.
float RadToDeg(float rad) {
    return static_cast<float>(rad * 180.0 / 3.14159265358979323846);
}

// Adds one jigglebone; a repeated bone is replaced in place. Shared by both loaders.
bool ApplyJiggleBone(ScriptState& c, int line, cm::JiggleBone jb) {
    for (cm::JiggleBone& prev : c.in.jigglebones) {
        if (_stricmp(prev.bonename.c_str(), jb.bonename.c_str()) == 0) {
            prev = std::move(jb); // last definition wins, in place
            return true;
        }
    }
    c.in.jigglebones.push_back(std::move(jb));
    if (c.in.jigglebones.size() > static_cast<size_t>(pulse::limits::kMaxJiggleBones))
        return c.Fail(line, "too many jigglebones");
    return true;
}

// Append one trigger. Rotations arrive in degrees, the position in model units. The writer stores
// 1/tolerance, so a zero tolerance would put an inf on disk - stock studiomdl divides unguarded, we
// refuse.
bool AddTrigger(ScriptState& c, int line, cm::ProceduralBone& pb, float tolDeg,
                const pm::Vector3& driverRotDeg, const pm::Vector3& helperRotDeg,
                const pm::Vector3& pos, bool absolutePose) {
    if (tolDeg <= 0.0f)
        return c.Fail(line, "trigger tolerance must be > 0");

    cm::ProceduralBoneTrigger tr;
    tr.absolutePose = absolutePose;
    tr.driverDelta = !absolutePose;
    tr.tolerance = DegToRad(tolDeg);
    pm::AngleQuaternion({DegToRad(driverRotDeg.x), DegToRad(driverRotDeg.y),
                         DegToRad(driverRotDeg.z)}, tr.trigger);
    pm::AngleQuaternion({DegToRad(helperRotDeg.x), DegToRad(helperRotDeg.y),
                         DegToRad(helperRotDeg.z)}, tr.quat);
    // scaled at parse time, where stock studiomdl applies g_currentscale
    tr.pos = {pos.x * c.in.scale, pos.y * c.in.scale, pos.z * c.in.scale};

    // hard cap: the .mdl reader walks exactly numtriggers entries. stock studiomdl truncates with a
    // warning rather than failing, as does the .pulsemdl loader - both front ends must land in the
    // same place.
    if (pb.triggers.size() >= static_cast<size_t>(pulse::limits::kMaxProceduralTriggers)) {
        std::fprintf(stderr, "animconstraint \"%s\": more than %d triggers; "
                             "dropping the rest\n",
                     pb.helpername.c_str(), pulse::limits::kMaxProceduralTriggers);
        return true;
    }
    pb.triggers.push_back(tr);
    return true;
}

// Adds one $driverbone. Shared by both loaders.
bool ApplyProceduralBone(ScriptState& c, int line, cm::ProceduralBone pb) {
    c.in.proceduralbones.push_back(std::move(pb));
    if (c.in.proceduralbones.size() > static_cast<size_t>(pulse::limits::kMaxProceduralBones))
        return c.Fail(line, "too many procedural bones");
    return true;
}

// Adds one $driveraimat. Shared by both loaders.
bool ApplyAimAtBone(ScriptState& c, int line, cm::AimAtBone ab) {
    c.in.aimatbones.push_back(std::move(ab));
    if (c.in.aimatbones.size() > static_cast<size_t>(pulse::limits::kMaxProceduralBones))
        return c.Fail(line, "too many procedural bones");
    return true;
}

// Scales the box like a vertex and appends it to its set. Shared by both loaders.
bool ApplyHbox(ScriptState& c, int line, cm::HitboxSet& set, cm::HitBox hb) {
    // scaled at parse time, where stock studiomdl calls scale_vertex
    hb.bmin = {hb.bmin.x * c.in.scale, hb.bmin.y * c.in.scale, hb.bmin.z * c.in.scale};
    hb.bmax = {hb.bmax.x * c.in.scale, hb.bmax.y * c.in.scale, hb.bmax.z * c.in.scale};
    if (hb.capsuleRadius > 0.0f) hb.capsuleRadius *= c.in.scale;

    set.hitboxes.push_back(std::move(hb));
    if (set.hitboxes.size() > static_cast<size_t>(pulse::limits::kMaxHitboxesPerSet))
        return c.Fail(line, "too many $hbox entries in set \"" + set.name + "\"");
    return true;
}

// Appends a finished set and makes it the target of following bare $hbox lines. Shared by both loaders.
bool ApplyHitboxSet(ScriptState& c, int line, cm::HitboxSet set) {
    c.in.hitboxsets.push_back(std::move(set));
    if (c.in.hitboxsets.size() > static_cast<size_t>(pulse::limits::kMaxHitboxSets))
        return c.Fail(line, "too many hitbox sets");
    c.activeHitboxSet = static_cast<int>(c.in.hitboxsets.size() - 1);
    return true;
}

// Adds one $ikchain. Shared by both loaders.
bool ApplyIkChain(ScriptState& c, int line, cm::IkChain chain) {
    c.in.ikchains.push_back(std::move(chain));
    if (c.in.ikchains.size() > static_cast<size_t>(pulse::limits::kMaxIkChains))
        return c.Fail(line, "too many ik chains");
    return true;
}

// Adds one $ikautoplaylock. Shared by both loaders.
bool ApplyIkAutoplayLock(ScriptState& c, int line, cm::IkLock lock) {
    c.in.ikautoplaylocks.push_back(std::move(lock));
    if (c.in.ikautoplaylocks.size() >
        static_cast<size_t>(pulse::limits::kMaxIkAutoplayLocks))
        return c.Fail(line, "too many ik autoplay locks");
    return true;
}

} // namespace pulse::loader::detail
