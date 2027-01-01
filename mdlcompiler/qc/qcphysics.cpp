// qcphysics.cpp - $physicsmodel and the legacy collision commands.

#include "qc/qccommands.h"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "common/diagnostic.h"
#include "script/scriptapply.h"
#include "script/sourcefiles.h"
#include "strcompat.h"

namespace pulse::loader::detail {

// ---------------------------------------------------------------------------
// $physicsmodel uses nested shape, joint, and markup commands. Its build type
// remains automatic; the legacy collision commands set it explicitly.
// ---------------------------------------------------------------------------

bool WantVec3(QcReader& c, const Token& cmd, pm::Vector3& v) {
    return c.WantFloat("an X value", cmd, v.x) &&
           c.WantFloat("a Y value", cmd, v.y) &&
           c.WantFloat("a Z value", cmd, v.z);
}

// $physicsshape fromfile <file> { }, fromrendermesh <$rendermesh> { }, or
// fromrender { }. Render modes share generation options; fromrendermesh
// limits generation to the named source.
//
// The shape name is not authored - a body is named by its BONE everywhere in
// the .phy, so the name is only ever a diagnostic label and is taken from
// whatever identifies the shape (its bone, its rendermesh, its file).
static bool ParsePhysShape(QcReader& c, const Token& cmd, const std::string& mode,
                    const std::string& ref, cm::PhysicsShape& sh) {
    const bool fromRender = mode != "fromfile";
    const bool fromMesh   = mode == "fromrendermesh";
    const std::string where = "$physicsshape " + mode;
    // the block is optional - every option in it has a default, so
    // `$physicsshape fromfile "phys.dmx"` alone is a whole shape
    const bool braced = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    if (braced)
        c.pos++;

    // importtype is named rather than numbered here (the .pulsemdl element
    // still takes the 0/1/2 the enum is built on)
    std::string importType = "perjoint";

    while (braced) {
        if (c.Eof())
            return c.Fail(cmd.line, where + ": missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            break;
        const std::string o = t.quoted ? std::string() : Lower(t.text);
        const Token sub{where + " " + t.text, t.line, false};

        // shared framing - scale, then rotate, then translate
        if (o == "offsetorigin") {
            if (!WantVec3(c, sub, sh.offsetOrigin)) return false;
        } else if (o == "offsetangles") {
            if (!WantVec3(c, sub, sh.offsetAngles)) return false;
            sh.offsetAnglesSet = true;
        } else if (o == "importscale") {
            if (!c.WantFloat("a scale", sub, sh.importScale)) return false;
        } else if (o == "parentbone") {
            if (!c.Want("a bone name", sub, sh.parentBone)) return false;
        } else if (o == "maxconvex") {
            if (!c.WantInt("a piece count", sub, sh.maxConvex)) return false;
            if (sh.maxConvex < 1 || sh.maxConvex > lim::kMaxConvexPieces)
                return c.Fail(t.line, where + ": maxconvex must be between 1 and " +
                                          std::to_string(lim::kMaxConvexPieces));
        } else if (!fromRender && o == "importtype") {
            if (!c.WantOption("perjoint, singlejoint or singlehull", sub, importType))
                return false;
            importType = Lower(importType);
        } else if (!fromRender && o == "concave") {
            sh.concave = true;
        } else if (!fromRender && o == "remove2d") {
            sh.remove2d = true;
        } else if (fromRender && (o == "decimationfactor" || o == "decimatefactor")) {
            if (!c.WantFloat("a factor", sub, sh.decimationFactor)) return false;
        } else if (fromRender && o == "cullweight") {
            if (!c.WantFloat("a weight", sub, sh.cullWeight)) return false;
        } else if (fromRender && o == "concavity") {
            if (!c.WantFloat("a concavity", sub, sh.concavity)) return false;
        } else if (fromRender && o == "maxhulls") {
            if (!c.WantInt("a hull count", sub, sh.maxHulls)) return false;
            if (sh.maxHulls < 0 || sh.maxHulls > lim::kMaxConvexPieces)
                return c.Fail(t.line, where + ": maxhulls must be between 0 and " +
                                          std::to_string(lim::kMaxConvexPieces));
        } else if (fromRender && o == "maxdepth") {
            if (!c.WantInt("a recursion depth", sub, sh.maxDepth)) return false;
            if (sh.maxDepth < 0 || sh.maxDepth > 10)
                return c.Fail(t.line, where + ": maxdepth must be between 0 and 10");
        } else if (fromRender && o == "extrabone") {
            std::string bone;
            if (!c.Want("a bone name", sub, bone)) return false;
            sh.extraSkinnedBones.push_back(std::move(bone));
        } else if (fromRender && !fromMesh && o == "excludemesh") {
            std::string mesh;
            if (!c.Want("a $rendermesh name", sub, mesh)) return false;
            sh.exceptionMeshNames.push_back(std::move(mesh));
        } else {
            return c.Fail(t.line, where + ": invalid syntax \"" + t.text + "\"");
        }
    }

    return ApplyPhysShape(c, cmd.line, mode, ref, importType, sh);
}

// Stock studiomdl stores a fifth of the friction $jointconstrain names.
static constexpr float kStockFrictionScale = 0.2f;

// True when the next token is a bare number - the optional trailing friction,
// as opposed to the next axis letter or '}'.
static bool AtNumber(QcReader& c) {
    if (c.Eof() || c.Cur().quoted)
        return false;
    const std::string& s = c.Cur().text;
    try {
        size_t used = 0;
        static_cast<void>(std::stof(s, &used));
        return used == s.size();
    } catch (const std::exception&) {
        return false;
    }
}

// $physicsshape primitive <type> <bone> ... - the physicsPrimitiveList shapes,
// one convex hull each, values in bone space and scaled by $scale:
//   box <mins xyz> <maxs xyz> [orientation xyz]   sphere <center xyz> <radius> [segments]
//   capsule <point0 xyz> <point1 xyz> <radius0> <radius1> [segments]
static bool ParsePhysPrimitive(QcReader& c, const Token& cmd, cm::PhysicsShape& sh) {
    std::string type;
    if (!c.WantOption("box, sphere or capsule", cmd, type) ||
        !c.Want("a bone name", cmd, sh.parentBone))
        return false;
    type = Lower(type);
    const std::string where = "$physicsshape primitive " + type;
    const Token sub{where, cmd.line, false};
    auto trailing = [&]() { return AtNumber(c) && c.Cur().line == cmd.line; };
    sh.name = sh.parentBone;

    std::vector<pm::Vector3>& pts = sh.primitivePoints;
    int segments = 6;
    if (type == "box") {
        pm::Vector3 mins, maxs, angles{};
        if (!WantVec3(c, sub, mins) || !WantVec3(c, sub, maxs))
            return false;
        if (trailing() && !WantVec3(c, sub, angles))
            return false;
        if (mins.x == maxs.x || mins.y == maxs.y || mins.z == maxs.z)
            return c.Fail(cmd.line, where + ": box is flat");
        source::TessellateBox(mins, maxs, angles, pts);
    } else if (type == "sphere") {
        pm::Vector3 center;
        float radius = 0.0f;
        if (!WantVec3(c, sub, center) || !c.WantFloat("a radius", sub, radius))
            return false;
        if (trailing() && !c.WantInt("a segment count", sub, segments))
            return false;
        if (!(radius > 0.0f))
            return c.Fail(cmd.line, where + ": radius must be greater than 0");
        source::TessellateSphere(center, radius, segments, pts);
    } else if (type == "capsule") {
        pm::Vector3 p0, p1;
        float r0 = 0.0f, r1 = 0.0f;
        if (!WantVec3(c, sub, p0) || !WantVec3(c, sub, p1) ||
            !c.WantFloat("a radius0", sub, r0) || !c.WantFloat("a radius1", sub, r1))
            return false;
        if (trailing() && !c.WantInt("a segment count", sub, segments))
            return false;
        if (!(r0 > 0.0f) && !(r1 > 0.0f))
            return c.Fail(cmd.line, where + ": needs a radius greater than 0");
        source::TessellateCapsule(p0, p1, r0, r1, segments, pts);
    } else {
        return c.Fail(cmd.line, "$physicsshape primitive: expected box, sphere or capsule, "
                                "got \"" + type + "\"");
    }
    for (pm::Vector3& p : pts)
        p = {p.x * c.in.scale, p.y * c.in.scale, p.z * c.in.scale};
    return true;
}

// $physicsjoint <bone> { x limit <min> <max> [friction] / y free / z fixed }
// Friction is the optional trailing NUMBER on an axis, not a keyword. Omitting
// it means 1, not 0 - write an explicit 0 for a frictionless joint.
//
// An omitted axis is LOCKED, not free - the compile stage zero-fills and only
// the axes named here move. Braces are optional: without them the axes run to
// the end of the line, and a '{' may not appear at all.
//
// `joint` may already hold axes from an earlier $physicsjoint on the same bone;
// naming an axis twice is an error either way, not a silent last-one-wins.
static bool ParsePhysJoint(QcReader& c, const Token& cmd, cm::PhysicsJoint& joint) {
    const std::string where = "$physicsjoint \"" + joint.bonename + "\"";
    const bool braced = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    if (braced)
        c.pos++;

    do {
        if (c.Eof())
            return c.Fail(cmd.line, where + (braced ? ": missing '}'"
                                                    : ": expected x, y or z"));
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (braced && !t.quoted && t.text == "}")
            break;

        cm::PhysicsJointAxis a;
        const std::string ax = t.quoted ? std::string() : Lower(t.text);
        if      (ax == "x") a.axis = 0;
        else if (ax == "y") a.axis = 1;
        else if (ax == "z") a.axis = 2;
        else return c.Fail(t.line, where + ": expected x, y" +
                                   (braced ? ", z or '}'" : " or z") + ", got \"" +
                                   t.text + "\"");
        for (const cm::PhysicsJointAxis& e : joint.axes)
            if (e.axis == a.axis)
                return c.Fail(t.line, where + ": " + ax + " is written more than once");

        const Token sub{where + " " + t.text, t.line, false};
        std::string type;
        if (!c.WantOption("free, limit or fixed", sub, type))
            return false;
        type = Lower(type);
        if      (type == "free")  a.type = 0;
        else if (type == "limit") a.type = 1;
        else if (type == "fixed") a.type = 2;
        else return c.Fail(t.line, where + ": unknown type \"" + type +
                                   "\" (expected free/limit/fixed)");

        if (a.type == 1 && (!c.WantFloat("a min angle", sub, a.min) ||
                            !c.WantFloat("a max angle", sub, a.max)))
            return false;
        // the next axis always starts with a letter or '}', so a bare number
        // here can only be the friction
        if (AtNumber(c) && !c.WantFloat("a friction value", sub, a.friction))
            return false;
        joint.axes.push_back(a);
    } while (braced || (!c.Eof() && c.Cur().line == cmd.line));
    return true;
}

// $physicsmarkup <bone> { ... } - the per-body override. Every field falls back
// to the $physicsmodel setting of the same name, so presence is what counts and
// an authored 0 has to beat a nonzero default.
//
// Braces are optional: without them the fields run to the end of the line, and
// a '{' may not appear at all.
//
// `mk` may already hold fields from an earlier $physicsmarkup on the same bone;
// writing a field twice is an error either way, not a silent last-one-wins.
static bool ParsePhysMarkup(QcReader& c, const Token& cmd, cm::PhysicsMarkup& mk) {
    const std::string where = "$physicsmarkup \"" + mk.bonename + "\"";
    const bool braced = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    if (braced)
        c.pos++;

    do {
        if (c.Eof())
            return c.Fail(cmd.line, where + (braced ? ": missing '}'"
                                                    : ": expects a field name"));
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (braced && !t.quoted && t.text == "}")
            break;
        const std::string o = t.quoted ? std::string() : Lower(t.text);
        const Token sub{where + " " + t.text, t.line, false};

        bool already = false;
        if      (o == "massbias")   already = mk.massBiasSet;
        else if (o == "mass")       already = mk.massSet;
        else if (o == "inertia")    already = mk.inertiaSet;
        else if (o == "damping")    already = mk.dampingSet;
        else if (o == "rotdamping") already = mk.rotdampingSet;
        else if (o == "skip")       already = mk.skip;
        else if (o == "mergeinto")  already = !mk.mergeInto.empty();
        if (already)
            return c.Fail(t.line, where + ": " + o + " is written more than once");

        if (o == "massbias") {
            if (!c.WantFloat("a bias", sub, mk.massBias)) return false;
            mk.massBiasSet = true;
        } else if (o == "mass") {
            if (!c.WantFloat("a mass in kg", sub, mk.mass)) return false;
            if (mk.mass <= 0.0f)
                return c.Fail(t.line, where + ": mass must be greater than 0");
            mk.massSet = true;
        } else if (o == "inertia") {
            if (!c.WantFloat("an inertia", sub, mk.inertia)) return false;
            mk.inertiaSet = true;
        } else if (o == "damping") {
            if (!c.WantFloat("a damping value", sub, mk.damping)) return false;
            mk.dampingSet = true;
        } else if (o == "rotdamping") {
            if (!c.WantFloat("a rotdamping value", sub, mk.rotdamping)) return false;
            mk.rotdampingSet = true;
        } else if (o == "skip") {
            mk.skip = true;
        } else if (o == "mergeinto") {
            if (!c.Want("a bone name", sub, mk.mergeInto)) return false;
        } else {
            return c.Fail(t.line, where + ": invalid syntax \"" + t.text + "\"");
        }
    } while (braced || (!c.Eof() && c.Cur().line == cmd.line));

    if (mk.skip && !mk.mergeInto.empty())
        return c.Fail(cmd.line, where + ": sets both skip and mergeinto - pick one");
    if (mk.massSet && mk.massBiasSet)
        return c.Fail(cmd.line, where + ": sets both mass and massbias - pick one");
    return true;
}

bool CmdPhysicsModel(QcReader& c, const Token& cmd) {
    if (!WantOpenBrace(c, cmd, cmd.text))
        return false;

    const size_t shapesBefore = c.in.physShapes.size();
    while (true) {
        if (c.Eof())
            return c.Fail(cmd.line, "$physicsmodel: missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            break;
        const std::string o = t.quoted ? std::string() : Lower(t.text);
        const Token sub{t.text, t.line, false};

        if (o == "$physicsshape") {
            std::string mode;
            if (!c.WantOption("fromfile, fromrendermesh, fromrender or primitive", sub, mode))
                return false;
            mode = Lower(mode);
            if (mode == "primitive") {
                cm::PhysicsShape sh;
                sh.kind = cm::PhysicsShapeKind::Primitive;
                if (!ParsePhysPrimitive(c, sub, sh))
                    return false;
                if (!ApplyPhysShapeAdd(c, t.line, std::move(sh)))
                    return false;
                continue;
            }
            if (mode != "fromfile" && mode != "fromrendermesh" && mode != "fromrender")
                return c.Fail(t.line, "$physicsshape: expected fromfile, fromrendermesh, "
                                      "fromrender or primitive, got \"" + mode + "\"");
            // the geometry reference rides on the command line, not inside the
            // block - fromrender has nothing to name, it takes the whole model
            std::string ref;
            if (mode != "fromrender") {
                if (!c.Want(mode == "fromfile" ? "a source filename" : "a $rendermesh name",
                            sub, ref))
                    return false;
                if (ref == "{") // else the missing ref reports as a missing brace
                    return c.Fail(t.line, "$physicsshape " + mode +
                                          ": expected a name before '{'");
            }
            cm::PhysicsShape sh;
            sh.kind = mode == "fromfile" ? cm::PhysicsShapeKind::FromFile
                                         : cm::PhysicsShapeKind::FromRender;
            if (!ParsePhysShape(c, t, mode, ref, sh))
                return false;
            if (!ApplyPhysShapeAdd(c, t.line, std::move(sh)))
                return false;
        } else if (o == "$physicsjoint") {
            // find-or-create by bone: a bone gets one entry however many
            // $physicsjoint lines name it, so the parser sees the axes already
            // written for it and rejects a second one
            std::string bone;
            if (!c.Want("a bone name", sub, bone))
                return false;
            cm::PhysicsJoint* joint = nullptr;
            for (auto& e : c.in.physJoints)
                if (_stricmp(e.bonename.c_str(), bone.c_str()) == 0) { joint = &e; break; }
            if (!joint) {
                c.in.physJoints.emplace_back();
                joint = &c.in.physJoints.back();
                joint->bonename = bone;
            }
            if (!ParsePhysJoint(c, t, *joint))
                return false;
        } else if (o == "$physicsmarkup") {
            // find-or-create by bone, same as $physicsjoint above
            std::string bone;
            if (!c.Want("a bone name", sub, bone))
                return false;
            cm::PhysicsMarkup* mk = nullptr;
            for (auto& e : c.in.physMarkups)
                if (_stricmp(e.bonename.c_str(), bone.c_str()) == 0) { mk = &e; break; }
            if (!mk) {
                c.in.physMarkups.emplace_back();
                mk = &c.in.physMarkups.back();
                mk->bonename = bone;
                mk->name = bone; // only ever used in diagnostics
            }
            if (!ParsePhysMarkup(c, t, *mk))
                return false;
        } else if (o == "$physicscollide") {
            // exactly two bones - the pair is symmetric, so a trailing list
            // would make one of them look like the subject
            cm::PhysicsCollidePair pair;
            if (!c.Want("a bone name", sub, pair.a) ||
                !c.Want("a second bone name", sub, pair.b))
                return false;
            c.in.physCollidePairs.push_back(std::move(pair));
        } else if (o == "$mass") {
            if (!c.WantFloat("a mass in kg", sub, c.in.physMass)) return false;
        } else if (o == "$automass") {
            c.in.physAutoMass = true;
        } else if (o == "$masscenter") {
            if (!WantVec3(c, sub, c.in.physMassCenter)) return false;
            c.in.physMassCenterSet = true;
        } else if (o == "$rootbone") {
            if (!c.Want("a bone name", sub, c.in.physRootBone)) return false;
        } else if (o == "$physicsnocollide") {
            // Subtracts from the $physicscollide lines ABOVE it - the .phy has
            // an allowed-pair list and no deny key, so there is nothing to
            // cancel that has not been written yet.
            std::string a, b;
            if (!c.Want("a bone name", sub, a) || !c.Want("a second bone name", sub, b))
                return false;
            std::vector<cm::PhysicsCollidePair>& pairs = c.in.physCollidePairs;
            const size_t before = pairs.size();
            pairs.erase(std::remove_if(pairs.begin(), pairs.end(),
                                       [&](const cm::PhysicsCollidePair& p) {
                                           return (_stricmp(p.a.c_str(), a.c_str()) == 0 &&
                                                   _stricmp(p.b.c_str(), b.c_str()) == 0) ||
                                                  (_stricmp(p.a.c_str(), b.c_str()) == 0 &&
                                                   _stricmp(p.b.c_str(), a.c_str()) == 0);
                                       }),
                        pairs.end());
            if (pairs.size() == before)
                pulse::diag::Warnf("$physicsnocollide \"%s\" \"%s\" matches no "
                            "$physicscollide above it - ignored\n", a.c_str(), b.c_str());
        } else if (o == "$noselfcollisions") {
            c.in.physNoSelfCollisions = true;
        } else if (o == "$assumeworldspace") {
            c.in.physAssumeWorldspace = true;
        } else if (o == "$damping") {
            if (!c.WantFloat("a damping value", sub, c.in.physDamping)) return false;
        } else if (o == "$rotdamping") {
            if (!c.WantFloat("a rotdamping value", sub, c.in.physRotdamping)) return false;
        } else if (o == "$inertia") {
            if (!c.WantFloat("an inertia", sub, c.in.physInertia)) return false;
        } else if (o == "$drag") {
            if (!c.WantFloat("a drag value", sub, c.in.physDrag)) return false;
        } else if (o == "$weldposition") {
            if (!c.WantFloat("a position epsilon", sub, c.in.physWeldPosition)) return false;
        } else if (o == "$weldnormal") {
            if (!c.WantFloat("a normal epsilon", sub, c.in.physWeldNormal)) return false;
        } else if (o == "$phyname") {
            if (!c.Want("a .phy name", sub, c.in.physName)) return false;
        } else if (o == "$animatedfriction") {
            c.in.physHasAnimatedFriction = true;
            if (!c.WantInt("a minimum friction", sub, c.in.physAnimFrictionMin) ||
                !c.WantInt("a maximum friction", sub, c.in.physAnimFrictionMax) ||
                !c.WantFloat("a ramp-in time", sub, c.in.physAnimFrictionTimeIn) ||
                !c.WantFloat("a ramp-out time", sub, c.in.physAnimFrictionTimeOut) ||
                !c.WantFloat("a hold time", sub, c.in.physAnimFrictionTimeHold))
                return false;
        } else {
            return c.Fail(t.line, "$physicsmodel: invalid syntax \"" + t.text + "\"");
        }
    }

    if (c.in.physShapes.size() == shapesBefore)
        c.shapelessPhysicsModelLine = cmd.line;

    // A zero or negative $mass is not rejected - the per-solid mass floor in
    // writephy clamps every body to 1 kg, which is what stock lands on too.
    return true;
}

static cm::PhysicsMarkup& LegacyMarkup(QcReader& c, const std::string& bone) {
    for (cm::PhysicsMarkup& mk : c.in.physMarkups)
        if (_stricmp(mk.bonename.c_str(), bone.c_str()) == 0)
            return mk;
    c.in.physMarkups.emplace_back();
    cm::PhysicsMarkup& mk = c.in.physMarkups.back();
    mk.name = mk.bonename = bone;
    return mk;
}

static cm::PhysicsJoint& LegacyJoint(QcReader& c, const std::string& bone) {
    for (cm::PhysicsJoint& joint : c.in.physJoints)
        if (_stricmp(joint.bonename.c_str(), bone.c_str()) == 0)
            return joint;
    c.in.physJoints.emplace_back();
    c.in.physJoints.back().bonename = bone;
    return c.in.physJoints.back();
}

static void RemovePhysicsPair(QcReader& c, const std::string& a, const std::string& b) {
    std::vector<cm::PhysicsCollidePair>& pairs = c.in.physCollidePairs;
    pairs.erase(std::remove_if(pairs.begin(), pairs.end(),
                               [&](const cm::PhysicsCollidePair& pair) {
                                   return (_stricmp(pair.a.c_str(), a.c_str()) == 0 &&
                                           _stricmp(pair.b.c_str(), b.c_str()) == 0) ||
                                          (_stricmp(pair.a.c_str(), b.c_str()) == 0 &&
                                           _stricmp(pair.b.c_str(), a.c_str()) == 0);
                               }),
                pairs.end());
}

static bool CmdLegacyCollision(QcReader& c, const Token& cmd, cm::PhysicsBuildMode mode) {
    std::string file;
    if (!c.Want("a collision source filename", cmd, file))
        return false;
    if (c.dataModelPhysics)
        return c.Fail(cmd.line, cmd.text + " cannot be combined with $datamodelphysics");
    if (Lower(file) == "blank")
        return c.Fail(cmd.line, cmd.text + " requires a source file; use $physicsmodel for generation");

    cm::PhysicsShape shape;
    shape.maxConvex = lim::kMaxConvexPieces;
    if (!LoadPhysicsFileShape(c, cmd.line, file, shape))
        return false;
    const size_t mainShape = c.in.physShapes.size();
    c.in.physShapes.push_back(std::move(shape));
    c.in.physBuildMode = mode;

    const bool braced = !c.Eof() && !c.Cur().quoted && c.Cur().text == "{";
    if (!braced)
        return true;
    c.pos++;

    int maxConvex = lim::kMaxConvexPieces;
    bool remove2d = false;
    for (;;) {
        if (c.Eof())
            return c.Fail(cmd.line, cmd.text + ": missing '}'");
        const Token t = c.toks[c.pos++];
        c.MarkOption();
        if (!t.quoted && t.text == "}")
            break;
        const std::string o = t.quoted ? std::string() : Lower(t.text);
        const Token sub{cmd.text + " " + t.text, t.line, false};

        if (o == "$mass") {
            if (!c.WantFloat("a mass in kg", sub, c.in.physMass)) return false;
            c.in.physAutoMass = false;
        } else if (o == "$automass" || o == "$calculatemass") {
            c.in.physAutoMass = true;
        } else if (o == "$inertia") {
            if (!c.WantFloat("an inertia", sub, c.in.physInertia)) return false;
        } else if (o == "$damping") {
            if (!c.WantFloat("a damping value", sub, c.in.physDamping)) return false;
        } else if (o == "$rotdamping") {
            if (!c.WantFloat("a rotdamping value", sub, c.in.physRotdamping)) return false;
        } else if (o == "$drag") {
            if (!c.WantFloat("a drag value", sub, c.in.physDrag)) return false;
        } else if (o == "$rollingdrag") {
            float ignored = 0.0f; // stock studiomdl reads it and writes nothing
            if (!c.WantFloat("a rolling drag value", sub, ignored)) return false;
        } else if (o == "$maxconvexpieces") {
            if (!c.WantInt("a piece count", sub, maxConvex)) return false;
            if (maxConvex < 1)
                return c.Fail(t.line, cmd.text + ": $maxconvexpieces must be at least 1");
        } else if (o == "$remove2d") {
            remove2d = true;
        } else if (o == "$concaveperjoint") {
            c.in.physLegacyConcavePerJoint = true;
        } else if (o == "$weldposition") {
            if (!c.WantFloat("a position epsilon", sub, c.in.physWeldPosition)) return false;
        } else if (o == "$weldnormal") {
            if (!c.WantFloat("a normal epsilon", sub, c.in.physWeldNormal)) return false;
        } else if (o == "$concave") {
            c.in.physLegacyConcave = true;
        } else if (o == "$convexhullcountoverride") {
            std::string ignored;
            if (!c.Want("an override value", sub, ignored)) return false;
        } else if (o == "$masscenter") {
            if (!WantVec3(c, sub, c.in.physMassCenter)) return false;
            c.in.physMassCenterSet = true;
        } else if (o == "$jointskip") {
            std::string bone;
            if (!c.Want("a bone name", sub, bone)) return false;
            cm::PhysicsMarkup& mk = LegacyMarkup(c, bone);
            mk.skip = true;
            mk.mergeInto.clear();
        } else if (o == "$jointmerge") {
            std::string parent, child;
            if (!c.Want("a parent bone name", sub, parent) ||
                !c.Want("a child bone name", sub, child)) return false;
            cm::PhysicsMarkup& mk = LegacyMarkup(c, child);
            mk.skip = false;
            mk.mergeInto = parent;
        } else if (o == "$rootbone") {
            if (!c.Want("a bone name", sub, c.in.physRootBone)) return false;
        } else if (o == "$jointconstrain") {
            std::string bone, axis, type;
            cm::PhysicsJointAxis a;
            if (!c.Want("a bone name", sub, bone) || !c.WantOption("an axis", sub, axis) ||
                !c.WantOption("free, fixed or limit", sub, type)) return false;
            // every number is optional; a missing angle is 0
            for (float* value : {&a.min, &a.max, &a.friction})
                if (AtNumber(c) && !c.WantFloat("a joint value", sub, *value)) return false;
            a.friction *= kStockFrictionScale;
            axis = Lower(axis);
            type = Lower(type);
            if      (axis == "x") a.axis = 0;
            else if (axis == "y") a.axis = 1;
            else if (axis == "z") a.axis = 2;
            else return c.Fail(t.line, sub.text + ": expected x, y or z");
            if      (type == "free")  { a.type = 0; a.min = -360.0f; a.max = 360.0f; }
            else if (type == "limit") { a.type = 1; }
            else if (type == "fixed") { a.type = 2; a.min = a.max = 0.0f; }
            else return c.Fail(t.line, sub.text + ": expected free, fixed or limit");
            cm::PhysicsJoint& joint = LegacyJoint(c, bone);
            auto existing = std::find_if(joint.axes.begin(), joint.axes.end(),
                                         [&](const cm::PhysicsJointAxis& value) {
                                             return value.axis == a.axis;
                                         });
            if (existing == joint.axes.end()) joint.axes.push_back(a);
            else *existing = a;
        } else if (o == "$jointinertia" || o == "$jointdamping" ||
                   o == "$jointrotdamping" || o == "$jointmassbias") {
            std::string bone;
            float value = 0.0f;
            if (!c.Want("a bone name", sub, bone) || !c.WantFloat("a value", sub, value))
                return false;
            cm::PhysicsMarkup& mk = LegacyMarkup(c, bone);
            if (o == "$jointinertia") { mk.inertia = value; mk.inertiaSet = true; }
            else if (o == "$jointdamping") { mk.damping = value; mk.dampingSet = true; }
            else if (o == "$jointrotdamping") { mk.rotdamping = value; mk.rotdampingSet = true; }
            else { mk.massBias = value; mk.massBiasSet = true; }
        } else if (o == "$noselfcollisions") {
            c.in.physNoSelfCollisions = true;
        } else if (o == "$jointcollide" || o == "$jointnocollide") {
            std::string a, b;
            if (!c.Want("a bone name", sub, a) || !c.Want("a second bone name", sub, b))
                return false;
            if (o == "$jointcollide") c.in.physCollidePairs.push_back({a, b});
            else RemovePhysicsPair(c, a, b);
        } else if (o == "$jointcollidealltoall") {
            const Token* open = c.Next();
            if (!open || open->quoted || open->text != "{")
                return c.Fail(t.line, sub.text + " expects '{'");
            std::vector<std::string> bones;
            for (;;) {
                const Token* bone = c.Next();
                if (!bone) return c.Fail(t.line, sub.text + ": missing '}'");
                if (!bone->quoted && bone->text == "}") break;
                if (bones.size() < 32) bones.push_back(bone->text);
            }
            
            for (size_t i = 0; i < bones.size(); i++)
                for (size_t j = 0; j < bones.size(); j++)
                    if (i != j)
                        c.in.physCollidePairs.push_back({bones[i], bones[j]});
        } else if (o == "$animatedfriction") {
            c.in.physHasAnimatedFriction = true;
            if (!c.WantInt("a minimum friction", sub, c.in.physAnimFrictionMin) ||
                !c.WantInt("a maximum friction", sub, c.in.physAnimFrictionMax) ||
                !c.WantFloat("a ramp-in time", sub, c.in.physAnimFrictionTimeIn) ||
                !c.WantFloat("a hold time", sub, c.in.physAnimFrictionTimeHold) ||
                !c.WantFloat("a ramp-out time", sub, c.in.physAnimFrictionTimeOut)) return false;
        } else if (o == "$assumeworldspace") {
            c.in.physAssumeWorldspace = true;
        } else if (o == "$addconvexsrc") {
            std::string extra;
            if (!c.Want("a collision source filename", sub, extra)) return false;
            cm::PhysicsShape extraShape;
            extraShape.maxConvex = maxConvex;
            extraShape.remove2d = remove2d;
            if (!LoadPhysicsFileShape(c, sub.line, extra, extraShape)) return false;
            c.in.physShapes.push_back(std::move(extraShape));
        } else if (o == "$generate" || o == "$generatemodel" || o == "$generatejoint" ||
                   o == "$addgeneratechild") {
            return c.Fail(t.line, t.text + " is not supported here; use $physicsmodel for generation");
        } else {
            return c.Fail(t.line, cmd.text + ": invalid syntax \"" + t.text + "\"");
        }
    }

    for (size_t i = mainShape; i < c.in.physShapes.size(); i++) {
        c.in.physShapes[i].maxConvex = maxConvex;
        c.in.physShapes[i].remove2d = remove2d;
    }
    c.in.physShapes[mainShape].concave =
        mode == cm::PhysicsBuildMode::Single ? c.in.physLegacyConcave
                                             : c.in.physLegacyConcavePerJoint;
    return true;
}

bool CmdCollisionModel(QcReader& c, const Token& cmd) {
    return CmdLegacyCollision(c, cmd, cm::PhysicsBuildMode::Single);
}

bool CmdCollisionJoints(QcReader& c, const Token& cmd) {
    return CmdLegacyCollision(c, cmd, cm::PhysicsBuildMode::Ragdoll);
}

// $datamodelphysics <file> - the DmePhysicsShape dags of a model DMX, each one
// rigid on its most-weighted bone, plus its physicsPrimitiveList capsules/boxes
// hulled per bone. Joints and mass stay in $physicsmodel.
bool CmdDataModelPhysics(QcReader& c, const Token& cmd) {
    std::string file;
    if (!c.Want("a source filename", cmd, file))
        return false;
    return ApplyDataModelPhysics(c, cmd.line, file);
}

// The $physicsmodel body commands, written at top level. Listed in the command
// table only so they report what is actually wrong instead of "unknown
// command" - the same reason $hbox is listed.
bool CmdPhysicsOutsideModel(QcReader& c, const Token& cmd) {
    return c.Fail(cmd.line, cmd.text + " must appear inside a $physicsmodel { } block");
}

} // namespace pulse::loader::detail
