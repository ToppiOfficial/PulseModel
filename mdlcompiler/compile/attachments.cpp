// attachments.cpp - attachments, eyes, mouths and hitboxes.

#include "compile/stages.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "common/diagnostic.h"

namespace pulse::compile::detail {

// ---------------------------------------------------------------------------
// RemoveDuplicateAttachments: drop true duplicates (same name AND same
// everything else), warn about same-name-different-parameter pairs.
// ---------------------------------------------------------------------------
static void RemoveDuplicateAttachments(Ctx& ctx) {
    std::vector<Attachment>& atts = ctx.out->attachments;
    for (int i = 0; i < static_cast<int>(atts.size()); ++i) {
        for (int j = static_cast<int>(atts.size()) - 1; j > i; --j) {
            // name compare is case-SENSITIVE in stock studiomdl (Q_strcmp)
            if (strcmp(atts[i].name.c_str(), atts[j].name.c_str()) != 0)
                continue;

            // ignore the compile-only IS_FROM_SOURCE marker when comparing
            if (_stricmp(atts[i].bonename.c_str(), atts[j].bonename.c_str()) != 0 ||
                atts[i].bone != atts[j].bone ||
                (atts[i].type & ~kAttachIsFromSource) != (atts[j].type & ~kAttachIsFromSource) ||
                atts[i].flags != atts[j].flags ||
                memcmp(&atts[i].local, &atts[j].local, sizeof(matrix3x4)) != 0) {
                fprintf(stderr,
                        "WARNING: Attachments with the same name but different parameters found: %s\n",
                        atts[i].name.c_str());
                continue;
            }

            atts.erase(atts.begin() + j);
        }
    }
}

// ---------------------------------------------------------------------------
// LinkAttachments: resolve each attachment's bone against the final
// global table (fallback: walk source ancestors to a surviving bone), then
// re-express `local` relative to the final realigned bone.
// ---------------------------------------------------------------------------
// LookupTexture's non-relative-vs-relative branch.
// DMX textures are stored relative-path-flagged with their full path, while a
// script names a bare material - so the query is extension-stripped and matched
// against the BASENAME of the stored name.
bool MaterialNameMatches(const std::string& stored, const std::string& query) {
    std::string q = query;
    size_t dot = q.find_last_of('.');
    size_t qslash = q.find_last_of("/\\");
    if (dot != std::string::npos && (qslash == std::string::npos || dot > qslash))
        q.resize(dot);

    size_t slash = stored.find_last_of("/\\");
    std::string base = slash == std::string::npos ? stored : stored.substr(slash + 1);
    return _stricmp(base.c_str(), q.c_str()) == 0;
}

// against the compiled model (CheckEyeballSetup runs after input.flexdescs has moved into the
// output). Find by name or append.
static int AddFlexDesc(Ctx& ctx, const std::string& name) {
    CompiledModel& m = *ctx.out;
    for (size_t i = 0; i < m.flexdescs.size(); ++i)
        if (_stricmp(m.flexdescs[i].name.c_str(), name.c_str()) == 0)
            return static_cast<int>(i);
    m.flexdescs.push_back({name});
    return static_cast<int>(m.flexdescs.size()) - 1;
}

// Resolves against the owning model's SOURCE bone table, so eye.org is in that bone's bind frame;
// ReLinkEyeballs links the bone to the global table later. One authored Eyeball binds to EVERY
// body carrying its material, not just the first.
bool SetupEyeballs(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    m.eyeballs.clear();

    for (const Eyeball& authored : ctx.in->eyeballs) {
        // the texture table is global; resolve the script's bare material name to its material
        // index there first
        int texture = -1;
        for (const auto& tex : m.mats->textures) {
            if (tex.material >= 0 && MaterialNameMatches(tex.name, authored.material)) {
                texture = tex.material;
                break;
            }
        }

        // then clone the eyeball onto every model carrying a mesh with that material. Meshes are
        // stored by material index, and eyeball->mesh is the ORDINAL of that material within
        // meshindex. Cloning happens BEFORE the derivation below so each clone transforms its own
        // authored values once, against its own model's bone table.
        size_t matches = 0;
        for (size_t mi = 0; mi < m.models.size() && texture >= 0; ++mi) {
            source::Source* ps = m.models[mi].source;
            if (!ps) continue;
            for (int i = 0; i < ps->nummeshes; ++i) {
                if (ps->meshindex[i] != texture)
                    continue;
                Eyeball clone = authored;
                clone.texture = texture;
                clone.model = static_cast<int>(mi);
                clone.mesh = i;
                m.eyeballs.push_back(clone);
                ++matches;
                break;
            }
        }
        if (matches == 0) {
            if (err) *err = "can't find eyeball texture \"" + authored.material + "\" on model";
            return false;
        }
    }

    matrix3x4 vtmp;
    pm::AngleMatrix(ctx.defaultRotation, vtmp);

    for (Eyeball& eye : m.eyeballs) {
        source::Source* psource = m.models[eye.model].source;

        for (int i = 0; i < psource->numbones; ++i) {
            if (_stricmp(psource->localBone[i].name.c_str(), eye.bonename.c_str()) == 0) {
                eye.bone = i;
                break;
            }
        }
        if (eye.bone < 0) {
            // names the body too: with multi-body binding this is most often a
            // bodygroup choice that carries the face material on a skeleton
            // that lacks the head bone
            if (err) *err = "unknown eyeball bone \"" + eye.bonename + "\" for eyeball \"" +
                            eye.name + "\" on body \"" + m.models[eye.model].name + "\"";
            return false;
        }

        const float scale = ctx.in->scale;
        Vector3 tmp = {eye.org.x * scale, eye.org.y * scale, eye.org.z * scale};

        // `center`: sit on the bbox center of the verts wearing the eyeball's
        // material (source verts are already $scale'd), with org as an offset in
        // FINAL axes - so un-rotate it back into source space. $translatemodel
        // drops out, an offset is a delta.
        if (eye.center) {
            const src::SrcMesh& sm = psource->mesh[eye.texture];
            if (sm.numvertices > 0) {
                Vector3 lo = psource->vertex[sm.vertexoffset].position, hi = lo;
                for (int i = 1; i < sm.numvertices; ++i) {
                    const Vector3& p = psource->vertex[sm.vertexoffset + i].position;
                    lo = {std::fmin(lo.x, p.x), std::fmin(lo.y, p.y), std::fmin(lo.z, p.z)};
                    hi = {std::fmax(hi.x, p.x), std::fmax(hi.y, p.y), std::fmax(hi.z, p.z)};
                }
                const Vector3 off = pm::VectorIRotate(tmp, vtmp);
                tmp = {(lo.x + hi.x) * 0.5f + off.x, (lo.y + hi.y) * 0.5f + off.y,
                       (lo.z + hi.z) * 0.5f + off.z};
                std::printf("eyeball \"%s\" center %.3f %.3f %.3f + offset %.3f %.3f %.3f "
                            "-> %.3f %.3f %.3f\n",
                            eye.name.c_str(), (lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f,
                            (lo.z + hi.z) * 0.5f, off.x, off.y, off.z, tmp.x, tmp.y, tmp.z);
            }
        }

        eye.radius *= scale;                                    // already halved by the loader
        eye.zoffset = std::tan(eye.zoffset * pm::kDeg2Rad);      // authored in degrees
        eye.iris_scale = eye.iris_scale != 0.0f ? 1.0f / (eye.iris_scale * scale) : 0.0f;

        ctx.eyeAbsZSum += std::fabs(tmp.z);
        ctx.eyeAbsZCount++;

        // translate eyeball into bone space, then derive up/forward by pushing
        // the world axes through defaultrotation and the same bone transform
        const matrix3x4& boneToPose = psource->boneToPose[eye.bone];
        eye.org = pm::VectorITransform(tmp, boneToPose);

        eye.up = pm::VectorIRotate(pm::VectorIRotate(Vector3{0, 0, 1}, vtmp), boneToPose);
        eye.forward = pm::VectorIRotate(pm::VectorIRotate(Vector3{1, 0, 0}, vtmp), boneToPose);
    }
    return true;
}

// ReLinkAttachments' eyeball tail: source bone -> global bone table index. The bone is looked up by
// name, since a bone removed after SetupEyeballs renumbers the source. A bone the prop archetypes
// renamed keeps its index.
void ReLinkEyeballs(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    for (Eyeball& eye : m.eyeballs) {
        if (eye.model < 0 || eye.bone < 0) continue;
        source::Source* psource = m.models[eye.model].source;
        if (!psource) continue;

        const int named = FindLocalBoneNamed(psource, eye.bonename.c_str());
        const int local = named >= 0 ? named : eye.bone;
        if (local < static_cast<int>(psource->boneLocalToGlobal.size()))
            eye.bone = psource->boneLocalToGlobal[local];
    }
}

// Mouth bones link against the final bone table.
bool LinkMouths(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;
    for (Mouth& mouth : m.mouths) {
        int k = FindGlobalBone(m, mouth.bonename);
        if (k < 0) {
            if (err) *err = "unknown mouth link '" + mouth.bonename + "'";
            return false;
        }
        mouth.bone = k;
    }
    return true;
}

// CheckEyeballSetup. Add_Flexdesc DEDUPS by name, so every
// missing lid slot across every eyeball shares ONE "dummy_eyelid" desc.
void CheckEyeballSetup(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    for (Eyeball& eye : m.eyeballs) {
        if (eye.upperlidflexdesc == -1) {
            int dummy = AddFlexDesc(ctx, "dummy_eyelid");
            eye.upperlidflexdesc = dummy;
            for (int k = 0; k < 3; ++k) {
                eye.upperflexdesc[k] = dummy;
                eye.uppertarget[k] = static_cast<float>(k - 1); // -1, 0, 1
            }
        }
        if (eye.lowerlidflexdesc == -1) {
            int dummy = AddFlexDesc(ctx, "dummy_eyelid");
            eye.lowerlidflexdesc = dummy;
            for (int k = 0; k < 3; ++k) {
                eye.lowerflexdesc[k] = dummy;
                eye.lowertarget[k] = static_cast<float>(k - 1);
            }
        }
    }
}

bool LinkAttachments(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    for (Attachment& att : m.attachments) {
        bool found = false;
        matrix3x4 boneToPose;
        matrix3x4 poseToBone;

        // Anchor model-space attachments to the model root.
        if (att.bonename.empty()) {
            int root = 0;
            for (size_t b = 0; b < m.bones.size(); ++b) {
                if (m.bones[b].parent == -1) {
                    root = static_cast<int>(b);
                    break;
                }
            }
            if (m.bones.empty()) {
                if (err) *err = "attachment " + att.name +
                                " has no bone and the model has no bones";
                return false;
            }
            att.bone = root;
            boneToPose = m.bones[root].boneToPose;
            poseToBone = pm::MatrixInvert(boneToPose);

            matrix3x4 world =
                (att.type & kAttachIsAbsolute) ? att.local
                                               : pm::ConcatTransforms(boneToPose, att.local);
            att.local = pm::ConcatTransforms(poseToBone, world);
            continue;
        }

        // search through known bones
        int k = FindGlobalBone(m, att.bonename);
        if (k >= 0) {
            att.bone = k;
            boneToPose = m.bones[k].boneToPose;
            poseToBone = pm::MatrixInvert(boneToPose);
            found = true;
        }

        if (!found) {
            // search all the loaded sources for the first occurrence of the
            // named bone, walking to the parent until one survived into the
            // output model
            for (auto& sp : ctx.in->sources) {
                src::Source* psource = sp.get();
                for (int q = 0; q < psource->numbones && !found; q++) {
                    if (_stricmp(att.bonename.c_str(), psource->localBone[q].name.c_str()) != 0)
                        continue;
                    boneToPose = psource->boneToPose[q];
                    int n = q;
                    while (n != -1 &&
                           psource->boneGlobalToLocal[psource->boneLocalToGlobal[n]] != n) {
                        n = psource->localBone[n].parent;
                    }
                    if (n == -1) {
                        if (err)
                            *err = "unable to find valid bone for attachment " + att.name +
                                   ":" + att.bonename;
                        return false;
                    }
                    poseToBone = pm::MatrixInvert(psource->boneToPose[n]);
                    att.bone = psource->boneLocalToGlobal[n];
                    found = true;
                }
                if (found)
                    break;
            }
        }

        if (!found) {
            if (err) *err = "attachment '" + att.name + "' links to unknown bone '" +
                            att.bonename + "'";
            return false;
        }

        matrix3x4 world;
        if (att.type & kAttachIsAbsolute)
            world = att.local;
        else
            world = pm::ConcatTransforms(boneToPose, att.local);

        att.local = pm::ConcatTransforms(poseToBone, world);
    }

    RemoveDuplicateAttachments(ctx);

    // flag all bones used by attachments
    for (const Attachment& att : m.attachments) {
        int j = att.bone;
        while (j != -1) {
            m.bones[j].flags |= BONE_USED_BY_ATTACHMENT;
            j = m.bones[j].parent;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// SetupHitBoxes - authored $hboxset sets, or one auto-generated set
// ---------------------------------------------------------------------------

// flag all bones used by hitboxes (up the ancestry)
static void MarkHitboxBones(CompiledModel& m) {
    for (const HitboxSet& s : m.hitboxsets) {
        for (const HitBox& hb : s.hitboxes) {
            int k = hb.bone;
            while (k != -1) {
                m.bones[k].flags |= BONE_USED_BY_HITBOX;
                k = m.bones[k].parent;
            }
        }
    }
}

bool SetupHitBoxes(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    // Explicit $hgroup values win; other bones inherit from their parent.
    for (Bone& b : m.bones)
        b.group = -9999;
    for (const auto& hitgroup : ctx.in->hitgroups) {
        const int bone = FindGlobalBone(m, hitgroup.first);
        if (bone == -1) {
            if (err) *err = "cannot find bone '" + hitgroup.first +
                            "' for hitgroup " + std::to_string(hitgroup.second);
            return false;
        }
        m.bones[bone].group = hitgroup.second;
    }
    for (Bone& b : m.bones) {
        if (b.group == -9999)
            b.group = b.parent == -1 ? 0 : m.bones[b.parent].group;
    }

    // authored sets: take them as written, resolve the bone names, and leave
    // the bone bmin/bmax at zero - only the auto path derives those
    if (!ctx.in->hitboxsets.empty()) {
        m.gflags &= ~STUDIOHDR_FLAGS_AUTOGENERATED_HITBOX;
        m.hitboxsets = ctx.in->hitboxsets;
        for (HitboxSet& s : m.hitboxsets) {
            for (HitBox& hb : s.hitboxes) {
                hb.bone = FindGlobalBone(m, hb.bonename);
                if (hb.bone == -1) {
                    if (err) *err = "cannot find bone '" + hb.bonename +
                                    "' for hitbox in set '" + s.name + "'";
                    return false;
                }

                // The engine's ray-vs-box test does not reorder min/max, so an
                // inverted axis turns the box inside out and bullets miss or hit wrong.
                if (hb.capsuleRadius <= 0.0f) {
                    char bounds[160];
                    std::snprintf(bounds, sizeof(bounds),
                                  "min (%g, %g, %g), max (%g, %g, %g)",
                                  hb.bmin.x, hb.bmin.y, hb.bmin.z,
                                  hb.bmax.x, hb.bmax.y, hb.bmax.z);
                    const std::string where = "box hitbox \"" + hb.name + "\" in set \"" +
                                              s.name + "\" on bone \"" + hb.bonename + "\"";
                    if (!std::isfinite(hb.bmin.x) || !std::isfinite(hb.bmin.y) ||
                        !std::isfinite(hb.bmin.z) || !std::isfinite(hb.bmax.x) ||
                        !std::isfinite(hb.bmax.y) || !std::isfinite(hb.bmax.z) ||
                        hb.bmin.x > hb.bmax.x || hb.bmin.y > hb.bmax.y ||
                        hb.bmin.z > hb.bmax.z) {
                        if (err) *err = where + " is inverted or non-finite: " + bounds +
                                        "; min must be <= max on every axis";
                        return false;
                    }
                    if (hb.bmin.x == hb.bmax.x || hb.bmin.y == hb.bmax.y ||
                        hb.bmin.z == hb.bmax.z)
                        pulse::diag::Warnf("%s has zero thickness: %s\n",
                                     where.c_str(), bounds);
                }
            }
        }
        MarkHitboxBones(m);
        return true;
    }

    m.hitboxsets.emplace_back();
    HitboxSet& set = m.hitboxsets.back();
    set.name = "default";
    m.gflags |= STUDIOHDR_FLAGS_AUTOGENERATED_HITBOX;

    // useBoneInBBox default: extents start at the bone origin. $skipboneinbbox
    // seeds them empty instead so a bone origin outside its own verts can't
    // inflate the box.
    for (Bone& b : m.bones) {
        if (ctx.in->skipBoneInBBox) {
            b.bmin = {9999.0f, 9999.0f, 9999.0f};
            b.bmax = {-9999.0f, -9999.0f, -9999.0f};
        } else {
            b.bmin = {0, 0, 0};
            b.bmax = {0, 0, 0};
        }
    }

    for (Model& model : m.models) {
        for (const LodVertex& v : model.vertices) {
            for (int n = 0; n < v.boneweight.numbones; n++) {
                int k = v.boneweight.bone[n];
                Vector3 p = pm::VectorITransform(v.position, m.bones[k].boneToPose);
                if (p.x < m.bones[k].bmin.x) m.bones[k].bmin.x = p.x;
                if (p.y < m.bones[k].bmin.y) m.bones[k].bmin.y = p.y;
                if (p.z < m.bones[k].bmin.z) m.bones[k].bmin.z = p.z;
                if (p.x > m.bones[k].bmax.x) m.bones[k].bmax.x = p.x;
                if (p.y > m.bones[k].bmax.y) m.bones[k].bmax.y = p.y;
                if (p.z > m.bones[k].bmax.z) m.bones[k].bmax.z = p.z;
            }
        }
    }

    // add in children
    for (size_t k = 0; k < m.bones.size(); k++) {
        int j = m.bones[k].parent;
        if (j != -1) {
            const Vector3& p = m.bones[k].pos;
            if (p.x < m.bones[j].bmin.x) m.bones[j].bmin.x = p.x;
            if (p.y < m.bones[j].bmin.y) m.bones[j].bmin.y = p.y;
            if (p.z < m.bones[j].bmin.z) m.bones[j].bmin.z = p.z;
            if (p.x > m.bones[j].bmax.x) m.bones[j].bmax.x = p.x;
            if (p.y > m.bones[j].bmax.y) m.bones[j].bmax.y = p.y;
            if (p.z > m.bones[j].bmax.z) m.bones[j].bmax.z = p.z;
        }
    }

    for (size_t k = 0; k < m.bones.size(); k++) {
        if (m.bones[k].bmin.x < m.bones[k].bmax.x - 1 &&
            m.bones[k].bmin.y < m.bones[k].bmax.y - 1 &&
            m.bones[k].bmin.z < m.bones[k].bmax.z - 1) {
            HitBox hb;
            hb.bone = static_cast<int>(k);
            hb.group = m.bones[k].group;
            hb.bmin = m.bones[k].bmin;
            hb.bmax = m.bones[k].bmax;
            set.hitboxes.push_back(hb);
        } else {
            m.bones[k].bmin = {0, 0, 0};
            m.bones[k].bmax = {0, 0, 0};
        }
    }

    MarkHitboxBones(m);
    return true;
}

// ---------------------------------------------------------------------------
// $attachment flexgroup/flexmorph/material: average the position of every vertex the selectors
// match and put the attachment there, offset by `origin`.
//
// Runs after RemapVertexAnimations - a flexkey's vanim indexes its model's
// vertex pool only once that pass has run - and before LinkAttachments, which
// still does the bone-space conversion for the absolute case.
//
// Every match contributes one sample, so a vertex two selectors both hit counts twice; that is
// stock studiomdl's union-of-selectors behavior.
// ---------------------------------------------------------------------------
bool GenerateVertexAveragedAttachments(Ctx& ctx, std::string* err) {
    CompiledModel& m = *ctx.out;

    for (Attachment& att : m.attachments) {
        if (!att.HasVertexSelectors())
            continue;

        const std::string where = "$attachment \"" + att.name + "\": ";
        Vector3 posSum{0, 0, 0};
        int vertCount = 0;
        std::vector<float> weightAccum(m.bones.size(), 0.0f);

        auto accumulate = [&](const Vector3& pos, const src::SrcBoneWeight& bw) {
            posSum.x += pos.x;
            posSum.y += pos.y;
            posSum.z += pos.z;
            vertCount++;
            for (int b = 0; b < bw.numbones; ++b)
                if (bw.bone[b] >= 0 && bw.bone[b] < static_cast<int>(weightAccum.size()))
                    weightAccum[bw.bone[b]] += bw.weight[b];
        };

        // --- flexmorph: a delta-state name, matched against the flexkey it was
        //     loaded as or the flexdesc(s) it drives (stereo splits the name) ---
        std::vector<uint8_t> keyPicked(m.flexkeys.size(), 0);
        auto descName = [&](int d) -> const char* {
            return (d >= 0 && d < static_cast<int>(m.flexdescs.size()))
                       ? m.flexdescs[d].name.c_str()
                       : "";
        };
        // flexpair 0 reads as "no pair", so it is only a desc when positive
        auto pairName = [&](int d) -> const char* { return d > 0 ? descName(d) : ""; };
        for (const std::string& morph : att.flexmorphs) {
            bool any = false;
            for (size_t k = 0; k < m.flexkeys.size(); ++k) {
                const FlexKey& key = m.flexkeys[k];
                if (_stricmp(key.animationname.c_str(), morph.c_str()) != 0 &&
                    _stricmp(descName(key.flexdesc), morph.c_str()) != 0 &&
                    _stricmp(pairName(key.flexpair), morph.c_str()) != 0)
                    continue;
                keyPicked[k] = 1;
                any = true;
            }
            if (!any) {
                if (err) *err = where + "unknown morph \"" + morph + "\"";
                return false;
            }
        }

        // --- flexgroup: match a flex controller's group, then every flexdesc a
        //     rule reading one of those controllers drives ---
        if (!att.flexgroups.empty()) {
            std::vector<uint8_t> ctrlUsed(m.flexcontrollers.size(), 0);
            int numCtrl = 0;
            for (size_t c = 0; c < m.flexcontrollers.size(); ++c) {
                // an empty type falls back to the controller name, the same way
                // the writer resolves it (flexreg.cpp)
                const FlexController& fc = m.flexcontrollers[c];
                const std::string& group = fc.type.empty() ? fc.name : fc.type;
                for (const std::string& want : att.flexgroups) {
                    if (_stricmp(group.c_str(), want.c_str()) != 0)
                        continue;
                    ctrlUsed[c] = 1;
                    numCtrl++;
                    break;
                }
            }
            if (numCtrl == 0) {
                if (err) *err = where + "no flex controller is in the listed flexgroup(s)";
                return false;
            }

            std::vector<uint8_t> descDriven(m.flexdescs.size(), 0);
            for (FlexRule& rule : m.flexrules) {
                bool driven = false;
                VisitRuleControllerRefs(rule, [&](int idx) {
                    if (idx >= 0 && idx < static_cast<int>(ctrlUsed.size()) && ctrlUsed[idx])
                        driven = true;
                    return idx;
                });
                if (driven && rule.flex >= 0 && rule.flex < static_cast<int>(descDriven.size()))
                    descDriven[rule.flex] = 1;
            }

            for (size_t k = 0; k < m.flexkeys.size(); ++k) {
                const FlexKey& key = m.flexkeys[k];
                const int descs[2] = {key.flexdesc, key.flexpair > 0 ? key.flexpair : -1};
                for (int d : descs) {
                    if (d >= 0 && d < static_cast<int>(descDriven.size()) && descDriven[d])
                        keyPicked[k] = 1;
                }
            }
        }

        // the picked morphs' moved vertices, in the model's final vertex pool
        for (size_t k = 0; k < m.flexkeys.size(); ++k) {
            if (!keyPicked[k])
                continue;
            const FlexKey& key = m.flexkeys[k];
            if (key.imodel < 0 || key.imodel >= static_cast<int>(m.models.size()))
                continue;
            const Model& model = m.models[key.imodel];
            for (const src::SrcVertAnim& va : key.vanim) {
                if (va.vertex < 0 || va.vertex >= static_cast<int>(model.vertices.size()))
                    continue;
                const LodVertex& lv = model.vertices[va.vertex];
                accumulate(lv.position, lv.boneweight);
            }
        }

        // --- material: every vertex drawn with a listed material, matched on
        //     the path- and extension-stripped name like the mesh removals ---
        if (!att.materials.empty()) {
            const src::MaterialTable& mats = ctx.in->mats;
            std::vector<uint8_t> matPicked(mats.materialToTexture.size(), 0);
            for (const std::string& want : att.materials) {
                const std::string base = FileBaseName(want);
                bool any = false;
                for (size_t i = 0; i < mats.materialToTexture.size(); ++i) {
                    const int tex = mats.materialToTexture[i];
                    if (tex < 0 || tex >= static_cast<int>(mats.textures.size()))
                        continue;
                    if (_stricmp(FileBaseName(mats.textures[tex].name).c_str(),
                                 base.c_str()) != 0)
                        continue;
                    matPicked[i] = 1;
                    any = true;
                }
                if (!any) {
                    if (err) *err = where + "unknown material \"" + want + "\"";
                    return false;
                }
            }

            for (const Model& model : m.models) {
                src::Source* ps = model.source;
                // globalVertices is what RemapVertices put in model space; the
                // material index lives on the pre-remap vertex at the same index
                if (!ps || ps->globalVertices.size() < ps->vertex.size())
                    continue;
                for (size_t v = 0; v < ps->vertex.size(); ++v) {
                    const int mat = ps->vertex[v].material;
                    if (mat < 0 || mat >= static_cast<int>(matPicked.size()) || !matPicked[mat])
                        continue;
                    accumulate(ps->globalVertices[v].position,
                               ps->globalVertices[v].boneweight);
                }
            }
        }

        if (vertCount == 0) {
            if (err) *err = where + "the selectors matched no vertices";
            return false;
        }

        const float inv = 1.0f / static_cast<float>(vertCount);
        // authored `origin` is the model-space offset from the average
        const Vector3 world{posSum.x * inv + att.local.m[0][3],
                            posSum.y * inv + att.local.m[1][3],
                            posSum.z * inv + att.local.m[2][3]};

        // no bone clause: take the one the collected vertices weight to most
        if (att.bonename.empty()) {
            int best = -1;
            float bestWeight = 0.0f;
            for (size_t b = 0; b < weightAccum.size(); ++b)
                if (weightAccum[b] > bestWeight) {
                    bestWeight = weightAccum[b];
                    best = static_cast<int>(b);
                }
            if (best < 0) {
                if (err) *err = where + "the matched vertices are weighted to no "
                                        "surviving bone; name one with `bone`";
                return false;
            }
            att.bonename = m.bones[best].name;
        }

        std::printf("attachment %s: averaged %d vert(s) -> %.4f %.4f %.4f on %s\n",
                    att.name.c_str(), vertCount, world.x, world.y, world.z,
                    att.bonename.c_str());

        // Absolute keeps the whole matrix in model space and LinkAttachments
        // converts it. Otherwise only the position is model space - the rotation
        // stays bone-local - so pre-transform it into the bone's frame and let
        // LinkAttachments' concat round-trip it unchanged. A bone missing from
        // the table falls back to absolute; LinkAttachments resolves those
        // through the source skeletons and the position still lands right.
        const int k = (att.type & kAttachIsAbsolute) ? -1 : FindGlobalBone(m, att.bonename);
        Vector3 local = world;
        if (k >= 0)
            local = pm::VectorITransform(world, m.bones[k].boneToPose);
        else
            att.type |= kAttachIsAbsolute;

        att.local.m[0][3] = local.x;
        att.local.m[1][3] = local.y;
        att.local.m[2][3] = local.z;
    }
    return true;
}

} // namespace pulse::compile::detail
