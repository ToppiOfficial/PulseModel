// qcwritebones.cpp - bones, procedural bones, attachments and hitboxes of the .qc.

#include "qc/qcwriter.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "apioutput.h"
#include "read/mdlread.h"

namespace mdldecompiler {

void WriteBones(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones || h.numbones <= 0)
        return;
    // static/simple collapse to one compiler-made bone ("static_prop" /
    // "prop_root"); re-declaring it would force a bone the source never had
    if (std::strcmp(Archetype(m), "general") != 0)
        return;
    const std::vector<std::string> names = BoneNames(m);
    const std::vector<LocalPose> poses = LocalPoses(m);

    q.Blank();
    int rebuilt = 0;
    for (int i = 0; i < h.numbones; ++i) {
        const int32_t p = bones[i].parent;
        rebuilt += poses[i].rebuilt;

        const std::string parent =
            (p >= 0 && static_cast<size_t>(p) < names.size()) ? names[p] : std::string();
        std::string line = "$definebone \"" + names[i] + "\" \"" + parent + "\" " +
                           V3(poses[i].pos) + " " + QAngleDeg(poses[i].rot);
        // The identity second sextet marks the bone pre-aligned. A bone table
        // read out of a finished .mdl is ALREADY realigned, and without this
        // RealignBones aims an $ikchain's first two links at their child a
        // SECOND time - which walks their bind pose off by tens of units.
        // Identity, not the stored srcbonetransform: the animations are in the
        // final frame too, so a real srcRealign would be applied to them twice.
        q.Line(line + "  0 0 0 0 0 0");
    }
    if (rebuilt)
        q.Line("// " + std::to_string(rebuilt) + " of " + std::to_string(h.numbones) +
               " bones stored a pos/rot that contradicts poseToBone - rebuilt from the matrix");
    int renamed = 0;
    for (int i = 0; i < h.numbones; ++i)
        renamed += (names[i] != m.Str(&bones[i], bones[i].sznameindex));
    if (renamed)
        q.Line("// " + std::to_string(renamed) + " of " + std::to_string(h.numbones) +
               " bone names were junk or duplicated - renamed bone_<index>, real names are lost");
}

// $bonemerge - the tag survives as a bone flag, so it reads straight back.
void WriteBoneMerges(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones || std::strcmp(Archetype(m), "general") != 0)
        return;
    const std::vector<std::string> names = BoneNames(m);

    bool any = false;
    for (int i = 0; i < h.numbones; ++i) {
        if (!(bones[i].flags & fm::BONE_USED_BY_BONE_MERGE))
            continue;
        if (!any) {
            q.Blank();
            any = true;
        }
        q.Line("$bonemerge \"" + names[i] + "\"");
    }
}

// $jigglebone. Every field of an active section is written, rather than diffed
// against the parser's defaults, so the block round-trips whatever those are.
// The constraint clauses are the exception - writing one sets its flag, so they
// follow the flags instead.
void WriteJiggleBones(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones || std::strcmp(Archetype(m), "general") != 0)
        return;
    const std::vector<std::string> names = BoneNames(m);

    for (int i = 0; i < h.numbones; ++i) {
        if (bones[i].proctype != fm::STUDIO_PROC_JIGGLE)
            continue;
        const fm::mstudiojigglebone_t* j =
            m.At<fm::mstudiojigglebone_t>(&bones[i], bones[i].procindex);
        if (!j)
            continue;
        const int32_t f = j->flags;
        auto kv = [&](const char* k, const std::string& v) {
            q.Line(std::string("        ") + k + " " + v);
        };

        // the common options are legal in every section but is_boing, so they
        // ride along in the first one that takes them
        const char* host = (f & fm::JIGGLE_IS_FLEXIBLE)      ? "is_flexible"
                           : (f & fm::JIGGLE_IS_RIGID)       ? "is_rigid"
                           : (f & fm::JIGGLE_HAS_BASE_SPRING) ? "has_base_spring"
                                                              : nullptr;
        auto common = [&](const char* sect) {
            if (!host || std::strcmp(host, sect) != 0)
                return;
            kv("length", F(j->length));
            kv("tip_mass", F(j->tipMass));
            kv("yaw_friction", F(j->yawFriction));
            kv("yaw_bounce", F(j->yawBounce));
            kv("pitch_friction", F(j->pitchFriction));
            kv("pitch_bounce", F(j->pitchBounce));
            if (f & fm::JIGGLE_HAS_ANGLE_CONSTRAINT)
                kv("angle_constraint", Deg(j->angleLimit));
            if (f & fm::JIGGLE_HAS_YAW_CONSTRAINT)
                kv("yaw_constraint", Deg(j->minYaw) + " " + Deg(j->maxYaw));
            if (f & fm::JIGGLE_HAS_PITCH_CONSTRAINT)
                kv("pitch_constraint", Deg(j->minPitch) + " " + Deg(j->maxPitch));
        };

        q.Blank();
        if (!host)
            q.Line("// no is_flexible/is_rigid/has_base_spring section - length, tip mass and the"
                   "\n// constraints have nowhere legal to go and are lost");
        q.Line("$jigglebone \"" + names[i] + "\" {");

        if (f & fm::JIGGLE_IS_FLEXIBLE) {
            q.Line("    is_flexible {");
            kv("yaw_stiffness", F(j->yawStiffness));
            kv("yaw_damping", F(j->yawDamping));
            kv("pitch_stiffness", F(j->pitchStiffness));
            kv("pitch_damping", F(j->pitchDamping));
            kv("along_stiffness", F(j->alongStiffness));
            kv("along_damping", F(j->alongDamping));
            if (!(f & fm::JIGGLE_HAS_LENGTH_CONSTRAINT))
                q.Line("        allow_length_flex");
            common("is_flexible");
            q.Line("    }");
        }
        if (f & fm::JIGGLE_IS_RIGID) {
            q.Line("    is_rigid {");
            common("is_rigid");
            q.Line("    }");
        }
        if (f & fm::JIGGLE_HAS_BASE_SPRING) {
            q.Line("    has_base_spring {");
            kv("stiffness", F(j->baseStiffness));
            kv("damping", F(j->baseDamping));
            kv("base_mass", F(j->baseMass));
            kv("left_constraint", F(j->baseMinLeft) + " " + F(j->baseMaxLeft));
            kv("left_friction", F(j->baseLeftFriction));
            kv("up_constraint", F(j->baseMinUp) + " " + F(j->baseMaxUp));
            kv("up_friction", F(j->baseUpFriction));
            kv("forward_constraint", F(j->baseMinForward) + " " + F(j->baseMaxForward));
            kv("forward_friction", F(j->baseForwardFriction));
            common("has_base_spring");
            q.Line("    }");
        }
        if (f & fm::JIGGLE_IS_BOING) {
            q.Line("    is_boing {");
            kv("impact_speed", F(j->boingImpactSpeed));
            // stored as a cosine; %.6f degrees keeps the round trip on the same float
            kv("impact_angle",
               F(static_cast<float>(std::acos(std::max(-1.0f, std::min(1.0f, j->boingImpactAngle))) *
                                    pm::kRad2Deg)));
            kv("damping_rate", F(j->boingDampingRate));
            kv("frequency", F(j->boingFrequency));
            kv("amplitude", F(j->boingAmplitude));
            q.Line("    }");
        }
        q.Line("}");
    }
}

// $driverbone. What is on disk is the helper pose parent-relative in full,
// which is what `absolute` means, so the block is written that way - the
// relative form would have the compiler fold the bind pose in a second time.
// basepos is 0 because it is already summed into each trigger's own offset.
void WriteDriverBones(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones || std::strcmp(Archetype(m), "general") != 0)
        return;
    const std::vector<std::string> names = BoneNames(m);

    for (int i = 0; i < h.numbones; ++i) {
        if (bones[i].proctype != fm::STUDIO_PROC_QUATINTERP)
            continue;
        const fm::mstudioquatinterpbone_t* qi =
            m.At<fm::mstudioquatinterpbone_t>(&bones[i], bones[i].procindex);
        if (!qi)
            continue;
        const fm::mstudioquatinterpinfo_t* tr =
            m.At<fm::mstudioquatinterpinfo_t>(qi, qi->triggerindex, qi->numtriggers);
        if (!tr)
            continue;
        const std::string driver =
            (qi->control >= 0 && static_cast<size_t>(qi->control) < names.size())
                ? names[qi->control]
                : std::string();

        q.Blank();
        q.Line("$driverbone \"" + names[i] + "\" \"" + driver + "\" absolute {");
        for (int t = 0; t < qi->numtriggers; ++t) {
            pm::RadianEuler driverRot, helperRot;
            pm::QuaternionAngles(tr[t].trigger, driverRot);
            pm::QuaternionAngles(tr[t].quat, helperRot);
            // the file keeps 1/tolerance; a zero would have been refused on the
            // way in, so the reciprocal is safe
            // RadianEuler order, not QAngle - a trigger's angles go straight
            // into AngleQuaternion, same as the VRD line they mirror
            q.Line("    trigger " + Deg(1.0f / tr[t].inv_tolerance) + "  " + V3Deg(driverRot) +
                   "  " + V3Deg(helperRot) + "  " + V3(tr[t].pos));
        }
        q.Line("}");
    }
}

// $driveraimat. The base position is not in the command - the compiler seeds it
// from the bone's rest pose - so a stored one that disagrees came from a VRD and
// is called out rather than silently dropped.
void WriteAimAtBones(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones || std::strcmp(Archetype(m), "general") != 0)
        return;
    const std::vector<std::string> names = BoneNames(m);
    const std::vector<LocalPose> poses = LocalPoses(m);
    const fm::mstudioattachment_t* atts =
        m.At<fm::mstudioattachment_t>(m.buf.data(), h.localattachmentindex, h.numlocalattachments);

    bool any = false;
    for (int i = 0; i < h.numbones; ++i) {
        const bool attach = bones[i].proctype == fm::STUDIO_PROC_AIMATATTACH;
        if (!attach && bones[i].proctype != fm::STUDIO_PROC_AIMATBONE)
            continue;
        const fm::mstudioaimatbone_t* ab =
            m.At<fm::mstudioaimatbone_t>(&bones[i], bones[i].procindex);
        if (!ab)
            continue;

        std::string target;
        if (attach) {
            if (atts && ab->aim >= 0 && ab->aim < h.numlocalattachments)
                target = m.Str(&atts[ab->aim], atts[ab->aim].sznameindex);
        } else if (ab->aim >= 0 && static_cast<size_t>(ab->aim) < names.size()) {
            target = names[ab->aim];
        }

        if (!any) {
            q.Blank();
            any = true;
        }
        const pm::Vector3& rest = poses[i].pos;
        if (std::fabs(ab->basepos.x - rest.x) > 0.01f ||
            std::fabs(ab->basepos.y - rest.y) > 0.01f ||
            std::fabs(ab->basepos.z - rest.z) > 0.01f)
            q.Line("// aim-at base position " + V3(ab->basepos) + " is not the bone's rest pose -"
                   " $driveraimat always uses the rest pose, so that offset is lost");
        q.Line("$driveraimat \"" + names[i] + "\" \"" + target + "\" " + V3(ab->upvector) + " " +
               V3(ab->aimvector));
    }
}

// $proceduralbones + the .vrd it names - the file form of $driverbone and
// $driveraimat, and the only spelling stock studiomdl has for either. Written
// beside the script; the aim-at block carries its own <basepos>, which the
// inline $driveraimat cannot.
void WriteProceduralBones(Qc& q, const Mdl& m, const std::string& dir) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiobone_t* bones =
        m.At<fm::mstudiobone_t>(m.buf.data(), h.boneindex, h.numbones);
    if (!bones || std::strcmp(Archetype(m), "general") != 0)
        return;
    const std::vector<std::string> names = BoneNames(m);
    const fm::mstudioattachment_t* atts =
        m.At<fm::mstudioattachment_t>(m.buf.data(), h.localattachmentindex, h.numlocalattachments);
    // stock's VRD scanner is a bare sscanf: whitespace-delimited, no quoting,
    // and it drops a name's prefix up to the first '.'. The prefix eating is
    // VRD-only - every other command in the script takes the full bone name.
    std::set<std::string> spaced;
    auto vrd = [&](std::string n) {
        const size_t dot = n.find('.');
        if (dot != std::string::npos)
            n.erase(0, dot + 1);
        if (n.find(' ') != std::string::npos)
            spaced.insert(n);
        return n;
    };
    auto pick = [&](int32_t i) {
        return vrd((i >= 0 && static_cast<size_t>(i) < names.size()) ? names[i] : std::string());
    };

    // One procedural bone. The triggers are kept as cells so their columns can
    // be padded to a common width once the block is complete.
    struct Block {
        std::string head;
        std::vector<std::string> tail;              // the aim-at value lines
        std::vector<std::vector<std::string>> rows; // <trigger>, keyword dropped
    };
    std::vector<Block> blocks;

    for (int i = 0; i < h.numbones; ++i) {
        if (bones[i].proctype == fm::STUDIO_PROC_QUATINTERP) {
            const fm::mstudioquatinterpbone_t* qi =
                m.At<fm::mstudioquatinterpbone_t>(&bones[i], bones[i].procindex);
            const fm::mstudioquatinterpinfo_t* tr =
                qi ? m.At<fm::mstudioquatinterpinfo_t>(qi, qi->triggerindex, qi->numtriggers)
                   : nullptr;
            if (!tr)
                continue;
            const int32_t ctl = qi->control;
            Block b;
            b.head = "<helper> " + vrd(names[i]) + " " + pick(bones[i].parent) + " " +
                     pick(ctl >= 0 && ctl < h.numbones ? bones[ctl].parent : -1) + " " + pick(ctl);
            for (int t = 0; t < qi->numtriggers; ++t) {
                pm::RadianEuler driverRot, helperRot;
                pm::QuaternionAngles(tr[t].trigger, driverRot);
                pm::QuaternionAngles(tr[t].quat, helperRot);
                b.rows.push_back({Deg(1.0f / tr[t].inv_tolerance), Deg(driverRot.x),
                                  Deg(driverRot.y), Deg(driverRot.z), Deg(helperRot.x),
                                  Deg(helperRot.y), Deg(helperRot.z), F(tr[t].pos.x),
                                  F(tr[t].pos.y), F(tr[t].pos.z)});
            }
            blocks.push_back(std::move(b));
            continue;
        }
        const bool attach = bones[i].proctype == fm::STUDIO_PROC_AIMATATTACH;
        if (!attach && bones[i].proctype != fm::STUDIO_PROC_AIMATBONE)
            continue;
        const fm::mstudioaimatbone_t* ab =
            m.At<fm::mstudioaimatbone_t>(&bones[i], bones[i].procindex);
        if (!ab)
            continue;
        std::string target;
        if (attach) {
            if (atts && ab->aim >= 0 && ab->aim < h.numlocalattachments)
                target = m.Str(&atts[ab->aim], atts[ab->aim].sznameindex);
        } else {
            target = pick(ab->aim);
        }
        Block b;
        b.head = "<aimconstraint> " + vrd(names[i]) + " " + pick(bones[i].parent) + " " +
                 vrd(target);
        b.tail = {"<aimvector> " + V3(ab->aimvector), "<upvector> " + V3(ab->upvector),
                  "<basepos> " + V3(ab->basepos)};
        blocks.push_back(std::move(b));
    }
    if (blocks.empty())
        return;

    // basepos is file-scoped and carries across helpers, so every block states
    // its own. A helper's is always 0 - the offset is summed into each trigger.
    std::vector<std::string> lines;
    for (const Block& b : blocks) {
        if (!lines.empty())
            lines.push_back("");
        lines.push_back(b.head);
        for (const std::string& t : b.tail)
            lines.push_back(t);
        if (b.rows.empty())
            continue;
        lines.push_back("<basepos> 0 0 0");
        std::vector<size_t> w(b.rows.front().size(), 0);
        for (const std::vector<std::string>& r : b.rows)
            for (size_t c = 0; c < r.size(); ++c)
                w[c] = std::max(w[c], r[c].size());
        for (const std::vector<std::string>& r : b.rows) {
            std::string s = "<trigger>";
            for (size_t c = 0; c < r.size(); ++c)
                // a wider gap opens each triple; padding trails the value so the
                // columns line up on the left
                s += (c == 1 || c == 4 || c == 7 ? "  " : " ") + r[c] +
                     std::string(w[c] - r[c].size(), ' ');
            s.erase(s.find_last_not_of(' ') + 1);
            lines.push_back(s);
        }
    }

    const std::string name = BaseName(dir) + ".vrd";
    if (!g_nomesh) {
        std::FILE* f = std::fopen((std::filesystem::path(dir) / name).string().c_str(), "wb");
        if (!f) {
            q.Blank();
            q.Line("// could not write " + name + " - the procedural bones are lost");
            return;
        }
        // a .vrd has no way to quote, so a name with a space in it splits into two
        // tokens and the line it is on will not parse
        for (const std::string& s : spaced)
            std::fprintf(f, "// \"%s\" has a space - the lines naming it will not parse\n",
                         s.c_str());
        for (const std::string& l : lines)
            std::fprintf(f, "%s\n", l.c_str());
        std::fclose(f);
        std::printf("\nprocedural bones:\n  wrote %s\n", name.c_str());
        RecordOutput((std::filesystem::path(dir) / name).string());
    }

    q.Blank();
    if (!spaced.empty())
        q.Line("// " + std::to_string(spaced.size()) +
               " bone name(s) in the .vrd contain a space, which it cannot quote - those"
               "\n// procedural bones will not load; rename them in the source");
    q.Line("$proceduralbones \"" + name + "\"");
}

void WriteAttachments(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudioattachment_t* atts =
        m.At<fm::mstudioattachment_t>(m.buf.data(), h.localattachmentindex, h.numlocalattachments);
    if (!atts || h.numlocalattachments <= 0)
        return;
    const std::vector<std::string> names = BoneNames(m);

    const int illumAtt = IllumAttachment(m);

    q.Blank();
    for (int i = 0; i < h.numlocalattachments; ++i) {
        if (i == illumAtt) // $illumposition re-emits it
            continue;
        // `rigid` / `absolute` are consumed at compile time and are not in the
        // file; the baked matrix reproduces the same result without them.
        pm::RadianEuler rot;
        pm::Vector3 pos;
        pm::MatrixAngles(pm::ConcatTransforms(StaticPropUnturn(m), atts[i].local), rot, pos);
        const std::string bone =
            (atts[i].localbone >= 0 && static_cast<size_t>(atts[i].localbone) < names.size())
                ? names[atts[i].localbone]
                : std::string();
        // stock takes the position bare after the bone and spells the rotation
        // `rotate`; both are the same QAngle either way
        std::string line = "$attachment \"" + std::string(m.Str(&atts[i], atts[i].sznameindex)) +
                           "\" \"" + bone + "\" " + (g_studiomdl ? "" : "origin ") + V3(pos) +
                           (g_studiomdl ? " rotate " : " angles ") + QAngleDeg(rot);
        if (atts[i].flags & 0x10000u) // ATTACHMENT_FLAG_WORLD_ALIGN
            line += " world_align";
        q.Line(line);
    }
}

void WriteHitboxes(Qc& q, const Mdl& m) {
    const fm::studiohdr_t& h = *m.hdr;
    const fm::mstudiohitboxset_t* sets =
        m.At<fm::mstudiohitboxset_t>(m.buf.data(), h.hitboxsetindex, h.numhitboxsets);
    if (!sets)
        return;

    if (h.flags & fm::STUDIOHDR_FLAGS_AUTOGENERATED_HITBOX) {
        // nothing was authored - let the compiler generate them again. The one
        // input that can't be re-derived that way is $skipboneinbbox: without
        // it every auto box is seeded at the bone's local origin (0,0,0), so a
        // box that ends up excluding it proves the flag was set.
        for (int s = 0; s < h.numhitboxsets; ++s) {
            const fm::mstudiobbox_t* boxes =
                m.At<fm::mstudiobbox_t>(&sets[s], sets[s].hitboxindex, sets[s].numhitboxes);
            for (int i = 0; boxes && i < sets[s].numhitboxes; ++i) {
                const fm::mstudiobbox_t& b = boxes[i];
                if (b.bbmin.x > 0.0f || b.bbmax.x < 0.0f || b.bbmin.y > 0.0f ||
                    b.bbmax.y < 0.0f || b.bbmin.z > 0.0f || b.bbmax.z < 0.0f) {
                    q.Blank();
                    q.Line("$skipboneinbbox");
                    return;
                }
            }
        }
        return;
    }

    const std::vector<std::string> names = BoneNames(m);

    for (int s = 0; s < h.numhitboxsets; ++s) {
        const fm::mstudiobbox_t* boxes =
            m.At<fm::mstudiobbox_t>(&sets[s], sets[s].hitboxindex, sets[s].numhitboxes);
        q.Blank();
        // stock's $hbox lines are top level, not a block body
        q.Line("$hboxset \"" + std::string(m.Str(&sets[s], sets[s].sznameindex)) + "\"" +
               (g_studiomdl ? "" : " {"));
        for (int i = 0; boxes && i < sets[s].numhitboxes; ++i) {
            const fm::mstudiobbox_t& b = boxes[i];
            const std::string bone =
                (b.bone >= 0 && static_cast<size_t>(b.bone) < names.size()) ? names[b.bone]
                                                                            : std::string();
            std::string line = (g_studiomdl ? "$hbox " : "    $hbox ") + std::to_string(b.group) +
                               " \"" + bone + "\" " + V3(b.bbmin) + "  " + V3(b.bbmax);
            // whitespace or junk is not a name worth restating
            std::string hbname = m.Str(&b, b.szhitboxnameindex);
            const size_t first = hbname.find_first_not_of(" \t");
            hbname = first == std::string::npos
                         ? std::string()
                         : hbname.substr(first, hbname.find_last_not_of(" \t") - first + 1);
            const bool hasName = CleanName(hbname);
            const bool capsule = b.flCapsuleRadius > 0.0f;
            const bool hasAngles = b.angOffsetOrientation.x || b.angOffsetOrientation.y ||
                                   b.angOffsetOrientation.z;
            if (g_studiomdl) {
                // stock $hbox trailing fields are positional (angles, radius, name),
                // so pad the earlier ones whenever a later one is present.
                if (capsule || hasName || hasAngles)
                    line += " " + V3(b.angOffsetOrientation);
                if (capsule || hasName)
                    line += " " + (capsule ? F(b.flCapsuleRadius) : std::string("0"));
                if (hasName)
                    line += " \"" + hbname + "\"";
            } else {
                if (capsule || hasAngles)
                    line += " angles " + V3(b.angOffsetOrientation);
                if (capsule)
                    line += " radius " + F(b.flCapsuleRadius);
                if (hasName)
                    line += " name \"" + hbname + "\"";
            }
            q.Line(line);
        }
        if (!g_studiomdl)
            q.Line("}");
    }
}

} // namespace mdldecompiler
