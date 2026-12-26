// writemdl.cpp - the .mdl: bones, models, textures and the header's tables. Block order, alignment macros
// and string-table insertion order are load-bearing.

#include "write/mdlbuffer.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "common/diagnostic.h"
#include "format/vvd.h"
#include "strcompat.h"

namespace pulse::writer::detail {

// bone-table-by-name qsort comparator
static int BoneNameCompare(const void* elem1, const void* elem2) {
    int index1 = *static_cast<const uint8_t*>(elem1);
    int index2 = *static_cast<const uint8_t*>(elem2);
    return _stricmp(g_m->bones[index1].name.c_str(), g_m->bones[index2].name.c_str());
}

// ---------------------------------------------------------------------------
// WriteBoneInfo
// ---------------------------------------------------------------------------
void WriteBoneInfo(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m) {
    int numbones = static_cast<int>(m.bones.size());

    fmt::mstudiobone_t* pbone = reinterpret_cast<fmt::mstudiobone_t*>(buf.p());
    phdr->numbones = numbones;
    phdr->boneindex = static_cast<int32_t>(buf.pos);

    g_strings.Add(buf, phdr, &phdr->surfacepropindex, m.surfaceprop.c_str());
    phdr->contents = m.contents;

    for (int i = 0; i < numbones; i++) {
        cm::Bone& b = m.bones[i];
        g_strings.Add(buf, &pbone[i], &pbone[i].sznameindex, b.name.c_str());
        pbone[i].parent = b.parent;
        pbone[i].flags = b.flags;
        pbone[i].procindex = 0;
        pbone[i].physicsbone = b.physicsbone;
        CopyV3(pbone[i].pos, b.pos);
        CopyV3(pbone[i].rot, b.rot);
        CopyV3(pbone[i].posscale, b.posscale);
        CopyV3(pbone[i].rotscale, b.rotscale);
        CopyM(pbone[i].poseToBone, pm::MatrixInvert(b.boneToPose));
        CopyQ(pbone[i].qAlignment, b.qAlignment);

        pm::Quaternion q;
        pm::AngleQuaternion(b.rot, q);
        pm::Quaternion aligned = q;
        pm::QuaternionAlign(b.qAlignment, q, aligned);
        CopyQ(pbone[i].quat, aligned);

        // per-bone surfaceprop defaults to the model's; contents arrives
        // already resolved by ApplyJointContents (which seeds it from the
        // model word), so a $jointcontents of 0 stays 0
        g_strings.Add(buf, &pbone[i], &pbone[i].surfacepropidx,
                      b.surfaceprop.empty() ? m.surfaceprop.c_str() : b.surfaceprop.c_str());
        pbone[i].contents = b.contents;
    }
    buf.pos += numbones * sizeof(fmt::mstudiobone_t);
    buf.Align4();

    // procedural bones. stock studiomdl writes them by kind in a fixed order - axisinterp,
    // quatinterp, jiggle - and each one back-patches its bone's proctype/procindex, where procindex
    // is a byte offset RELATIVE to the owning mstudiobone_t. We produce quatinterp and jiggle.
    if (!m.proceduralbones.empty()) {
        fmt::mstudioquatinterpbone_t* pProc =
            reinterpret_cast<fmt::mstudioquatinterpbone_t*>(buf.p());

        // the whole bone array is claimed and aligned FIRST, then each bone's
        // triggers are appended after it - so the triggers of all bones follow
        // the array rather than interleaving with it
        buf.pos += m.proceduralbones.size() * sizeof(fmt::mstudioquatinterpbone_t);
        buf.Align4();

        for (size_t i = 0; i < m.proceduralbones.size(); i++) {
            const cm::ProceduralBone& pb = m.proceduralbones[i];
            int k = pb.helper;
            pbone[k].procindex = static_cast<int32_t>(
                reinterpret_cast<uint8_t*>(&pProc[i]) - reinterpret_cast<uint8_t*>(&pbone[k]));
            pbone[k].proctype = fmt::STUDIO_PROC_QUATINTERP;

            pProc[i].control = pb.driver;
            pProc[i].numtriggers = static_cast<int32_t>(pb.triggers.size());

            fmt::mstudioquatinterpinfo_t* pTrigger =
                reinterpret_cast<fmt::mstudioquatinterpinfo_t*>(buf.p());
            pProc[i].triggerindex = static_cast<int32_t>(
                reinterpret_cast<uint8_t*>(pTrigger) - reinterpret_cast<uint8_t*>(&pProc[i]));
            buf.pos += pb.triggers.size() * sizeof(fmt::mstudioquatinterpinfo_t);

            for (size_t t = 0; t < pb.triggers.size(); t++) {
                const cm::ProceduralBoneTrigger& tr = pb.triggers[t];
                // computed in DOUBLE, then narrowed, per stock studiomdl. The loader guarantees
                // tolerance > 0.
                pTrigger[t].inv_tolerance =
                    static_cast<float>(1.0 / static_cast<double>(tr.tolerance));
                CopyQ(pTrigger[t].trigger, tr.trigger);
                CopyV3(pTrigger[t].pos, tr.pos);
                CopyQ(pTrigger[t].quat, tr.quat);
            }
        }
        // no Align4 here: stock studiomdl leaves pData where the last trigger ended
        // mstudioquatinterpinfo_t is 48 bytes off a 4-aligned base, so the next block is aligned
        // regardless.
    }

    if (!m.jigglebones.empty()) {
        fmt::mstudiojigglebone_t* jiggle =
            reinterpret_cast<fmt::mstudiojigglebone_t*>(buf.p());

        for (size_t i = 0; i < m.jigglebones.size(); i++) {
            const cm::JiggleBone& jb = m.jigglebones[i];
            int k = jb.bone;
            pbone[k].procindex = static_cast<int32_t>(
                reinterpret_cast<uint8_t*>(&jiggle[i]) - reinterpret_cast<uint8_t*>(&pbone[k]));
            pbone[k].proctype = fmt::STUDIO_PROC_JIGGLE;

            fmt::mstudiojigglebone_t& d = jiggle[i];
            d.flags = jb.flags;
            d.length = jb.length;
            d.tipMass = jb.tipMass;
            d.yawStiffness = jb.yawStiffness;
            d.yawDamping = jb.yawDamping;
            d.pitchStiffness = jb.pitchStiffness;
            d.pitchDamping = jb.pitchDamping;
            d.alongStiffness = jb.alongStiffness;
            d.alongDamping = jb.alongDamping;
            d.angleLimit = jb.angleLimit;
            d.minYaw = jb.minYaw;
            d.maxYaw = jb.maxYaw;
            d.yawFriction = jb.yawFriction;
            d.yawBounce = jb.yawBounce;
            d.minPitch = jb.minPitch;
            d.maxPitch = jb.maxPitch;
            d.pitchFriction = jb.pitchFriction;
            d.pitchBounce = jb.pitchBounce;
            d.baseMass = jb.baseMass;
            d.baseStiffness = jb.baseStiffness;
            d.baseDamping = jb.baseDamping;
            d.baseMinLeft = jb.baseMinLeft;
            d.baseMaxLeft = jb.baseMaxLeft;
            d.baseLeftFriction = jb.baseLeftFriction;
            d.baseMinUp = jb.baseMinUp;
            d.baseMaxUp = jb.baseMaxUp;
            d.baseUpFriction = jb.baseUpFriction;
            d.baseMinForward = jb.baseMinForward;
            d.baseMaxForward = jb.baseMaxForward;
            d.baseForwardFriction = jb.baseForwardFriction;
            d.boingImpactSpeed = jb.boingImpactSpeed;
            d.boingImpactAngle = jb.boingImpactAngle;
            d.boingDampingRate = jb.boingDampingRate;
            d.boingFrequency = jb.boingFrequency;
            d.boingAmplitude = jb.boingAmplitude;
        }
        buf.pos += m.jigglebones.size() * sizeof(fmt::mstudiojigglebone_t);
        buf.Align4();
    }

    // aim-at bones come last of the procedural kinds
    if (!m.aimatbones.empty()) {
        fmt::mstudioaimatbone_t* pProc =
            reinterpret_cast<fmt::mstudioaimatbone_t*>(buf.p());

        for (size_t i = 0; i < m.aimatbones.size(); i++) {
            const cm::AimAtBone& ab = m.aimatbones[i];
            int k = ab.bone;
            pbone[k].procindex = static_cast<int32_t>(
                reinterpret_cast<uint8_t*>(&pProc[i]) - reinterpret_cast<uint8_t*>(&pbone[k]));
            // an attachment target switches both the proctype and what `aim`
            // indexes into
            pbone[k].proctype = ab.aimAttach == -1 ? fmt::STUDIO_PROC_AIMATBONE
                                                   : fmt::STUDIO_PROC_AIMATATTACH;
            pProc[i].parent = ab.parent;
            pProc[i].aim = ab.aimAttach == -1 ? ab.aimBone : ab.aimAttach;
            CopyV3(pProc[i].aimvector, ab.aimvector);
            CopyV3(pProc[i].upvector, ab.upvector);
            CopyV3(pProc[i].basepos, ab.basepos);
        }
        buf.pos += m.aimatbones.size() * sizeof(fmt::mstudioaimatbone_t);
        buf.Align4();
    }

    // bone controllers: -1 everywhere, zero controllers
    for (int i = 0; i < numbones; i++)
        for (int j = 0; j < 6; j++)
            pbone[i].bonecontroller[j] = -1;

    phdr->numbonecontrollers = 0;
    phdr->bonecontrollerindex = static_cast<int32_t>(buf.pos);
    buf.Align4();

    // attachments (`type` is compile-only, never written)
    fmt::mstudioattachment_t* pattachment =
        reinterpret_cast<fmt::mstudioattachment_t*>(buf.p());
    phdr->numlocalattachments = static_cast<int32_t>(m.attachments.size());
    phdr->localattachmentindex = static_cast<int32_t>(buf.pos);
    for (size_t i = 0; i < m.attachments.size(); i++) {
        const cm::Attachment& att = m.attachments[i];
        pattachment[i].localbone = att.bone;
        g_strings.Add(buf, &pattachment[i], &pattachment[i].sznameindex, att.name.c_str());
        CopyM(pattachment[i].local, att.local);
        pattachment[i].flags = att.flags;
    }
    buf.pos += m.attachments.size() * sizeof(fmt::mstudioattachment_t);
    buf.Align4();

    // hitbox sets
    phdr->numhitboxsets = static_cast<int32_t>(m.hitboxsets.size());
    fmt::mstudiohitboxset_t* hitboxset = reinterpret_cast<fmt::mstudiohitboxset_t*>(buf.p());
    phdr->hitboxsetindex = static_cast<int32_t>(buf.pos);
    buf.pos += m.hitboxsets.size() * sizeof(fmt::mstudiohitboxset_t);
    buf.Align4();

    for (size_t s = 0; s < m.hitboxsets.size(); s++, hitboxset++) {
        cm::HitboxSet& set = m.hitboxsets[s];
        g_strings.Add(buf, hitboxset, &hitboxset->sznameindex, set.name.c_str());
        hitboxset->numhitboxes = static_cast<int32_t>(set.hitboxes.size());
        hitboxset->hitboxindex =
            static_cast<int32_t>(buf.pos - (reinterpret_cast<uint8_t*>(hitboxset) - buf.start()));

        fmt::mstudiobbox_t* pbbox = reinterpret_cast<fmt::mstudiobbox_t*>(buf.p());
        for (size_t i = 0; i < set.hitboxes.size(); i++) {
            pbbox[i].bone = set.hitboxes[i].bone;
            pbbox[i].group = set.hitboxes[i].group;
            CopyV3(pbbox[i].bbmin, set.hitboxes[i].bmin);
            CopyV3(pbbox[i].bbmax, set.hitboxes[i].bmax);
            CopyV3(pbbox[i].angOffsetOrientation, set.hitboxes[i].angOffset);
            pbbox[i].flCapsuleRadius = set.hitboxes[i].capsuleRadius;
            pbbox[i].szhitboxnameindex = 0;
            g_strings.Add(buf, &pbbox[i], &pbbox[i].szhitboxnameindex,
                          set.hitboxes[i].name.c_str());
        }
        buf.pos += set.hitboxes.size() * sizeof(fmt::mstudiobbox_t);
        buf.Align4();
    }

    // bone table by name (qsort)
    uint8_t* pBoneTable = buf.p();
    phdr->bonetablebynameindex = static_cast<int32_t>(buf.pos);
    for (int i = 0; i < numbones; i++)
        pBoneTable[i] = static_cast<uint8_t>(i);
    g_m = &m;
    if (numbones > 0)
        qsort(pBoneTable, numbones, sizeof(uint8_t), BoneNameCompare);
    g_m = nullptr;
    buf.pos += numbones * sizeof(uint8_t);
    buf.Align4();
}

// ---------------------------------------------------------------------------
// WriteModel - bodyparts, models, meshes (no flex/eyeballs)
// ---------------------------------------------------------------------------
void WriteModel(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m) {
    // stock studiomdl's "ik/pose" line covers everything from here through the pose parameters -
    // bodyparts, flex tables, ik chains, mouths
    const size_t ikPoseStart = buf.pos;
    fmt::mstudiobodyparts_t* pbodypart = reinterpret_cast<fmt::mstudiobodyparts_t*>(buf.p());
    phdr->numbodyparts = static_cast<int32_t>(m.bodyparts.size());
    phdr->bodypartindex = static_cast<int32_t>(buf.pos);
    buf.pos += m.bodyparts.size() * sizeof(fmt::mstudiobodyparts_t);

    fmt::mstudiomodel_t* pmodel = reinterpret_cast<fmt::mstudiomodel_t*>(buf.p());
    buf.pos += m.models.size() * sizeof(fmt::mstudiomodel_t);

    {
        int j = 0;
        for (size_t i = 0; i < m.bodyparts.size(); i++) {
            g_strings.Add(buf, &pbodypart[i], &pbodypart[i].sznameindex,
                          m.bodyparts[i].name.c_str());
            pbodypart[i].nummodels = static_cast<int32_t>(m.bodyparts[i].modelIndices.size());
            pbodypart[i].base = m.bodyparts[i].base;
            pbodypart[i].modelindex = static_cast<int32_t>(
                reinterpret_cast<uint8_t*>(&pmodel[j]) -
                reinterpret_cast<uint8_t*>(&pbodypart[i]));
            j += static_cast<int>(m.bodyparts[i].modelIndices.size());
        }
    }
    buf.Align4();

    // write global flex names
    {
        fmt::mstudioflexdesc_t* pflexdesc = reinterpret_cast<fmt::mstudioflexdesc_t*>(buf.p());
        phdr->numflexdesc = static_cast<int32_t>(m.flexdescs.size());
        phdr->flexdescindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.flexdescs.size() * sizeof(fmt::mstudioflexdesc_t);
        buf.Align4();
        for (size_t j = 0; j < m.flexdescs.size(); j++)
            g_strings.Add(buf, &pflexdesc[j], &pflexdesc[j].szFACSindex,
                          m.flexdescs[j].name.c_str());
    }

    // write global flex controllers
    {
        fmt::mstudioflexcontroller_t* pflexcontroller =
            reinterpret_cast<fmt::mstudioflexcontroller_t*>(buf.p());
        phdr->numflexcontrollers = static_cast<int32_t>(m.flexcontrollers.size());
        phdr->flexcontrollerindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.flexcontrollers.size() * sizeof(fmt::mstudioflexcontroller_t);
        buf.Align4();
        for (size_t j = 0; j < m.flexcontrollers.size(); j++) {
            g_strings.Add(buf, &pflexcontroller[j], &pflexcontroller[j].sznameindex,
                          m.flexcontrollers[j].name.c_str());
            g_strings.Add(buf, &pflexcontroller[j], &pflexcontroller[j].sztypeindex,
                          m.flexcontrollers[j].type.c_str());
            pflexcontroller[j].min = m.flexcontrollers[j].min;
            pflexcontroller[j].max = m.flexcontrollers[j].max;
            pflexcontroller[j].localToGlobal = -1; // remapped at load time
        }
        // a computed size, not a delta - stock studiomdl reports the table only
        Report(g_mdlReport, "flexcontrollers  %7zu bytes (%d)",
               m.flexcontrollers.size() * sizeof(fmt::mstudioflexcontroller_t),
               static_cast<int>(m.flexcontrollers.size()));
    }

    // write flex rules + inline op arrays
    {
        fmt::mstudioflexrule_t* pflexrule = reinterpret_cast<fmt::mstudioflexrule_t*>(buf.p());
        phdr->numflexrules = static_cast<int32_t>(m.flexrules.size());
        phdr->flexruleindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.flexrules.size() * sizeof(fmt::mstudioflexrule_t);
        buf.Align4();

        for (size_t j = 0; j < m.flexrules.size(); j++) {
            pflexrule[j].flex = m.flexrules[j].flex;
            pflexrule[j].numops = static_cast<int32_t>(m.flexrules[j].ops.size());
            pflexrule[j].opindex = static_cast<int32_t>(
                buf.p() - reinterpret_cast<uint8_t*>(&pflexrule[j]));

            fmt::mstudioflexop_t* pflexop = reinterpret_cast<fmt::mstudioflexop_t*>(buf.p());
            for (size_t i = 0; i < m.flexrules[j].ops.size(); i++) {
                pflexop[i].op = m.flexrules[j].ops[i].op;
                pflexop[i].d.index = m.flexrules[j].ops[i].d.index; // raw union copy
            }
            buf.pos += sizeof(fmt::mstudioflexop_t) * m.flexrules[j].ops.size();
            buf.Align4();
        }
    }

    // write flex controller UI: one entry per remap; leftover
    // controllers pair adjacent right_/left_ names, else simple passthru
    {
        phdr->numflexcontrollerui = 0;
        phdr->flexcontrolleruiindex = static_cast<int32_t>(buf.pos);

        const size_t numControllers = m.flexcontrollers.size();
        std::vector<uint8_t> handled(numControllers, 0);

        // case-SENSITIVE prefix check (StringAfterPrefixCaseSensitive)
        auto afterPrefix = [](const std::string& s, const char* prefix) -> const char* {
            size_t n = strlen(prefix);
            return s.compare(0, n, prefix) == 0 ? s.c_str() + n : nullptr;
        };

        for (size_t j = 0; j < numControllers; ++j) {
            if (handled[j])
                continue;

            fmt::mstudioflexcontrollerui_t* pUI =
                reinterpret_cast<fmt::mstudioflexcontrollerui_t*>(buf.p());
            // offset of a controller entry relative to THIS ui struct
            auto ctrlIndex = [&](int idx) {
                return static_cast<int32_t>(phdr->flexcontrollerindex -
                                            static_cast<int32_t>(buf.pos) +
                                            idx * static_cast<int32_t>(
                                                      sizeof(fmt::mstudioflexcontroller_t)));
            };

            bool found = false;
            for (const source::ControllerRemap& remap : m.flexControllerRemaps) {
                int ji = static_cast<int>(j);
                if (ji != remap.index && ji != remap.leftIndex && ji != remap.rightIndex &&
                    ji != remap.multiIndex)
                    continue;

                g_strings.Add(buf, pUI, &pUI->sznameindex, remap.name.c_str());
                pUI->stereo = remap.stereo ? 1 : 0;
                if (remap.stereo) {
                    pUI->szindex0 = ctrlIndex(remap.leftIndex);
                    handled[remap.leftIndex] = 1;
                    pUI->szindex1 = ctrlIndex(remap.rightIndex);
                    handled[remap.rightIndex] = 1;
                } else {
                    pUI->szindex0 = ctrlIndex(remap.index);
                    handled[remap.index] = 1;
                    pUI->szindex1 = 0;
                }
                pUI->remaptype = static_cast<uint8_t>(remap.type);
                if (remap.type == source::RemapType::NWay ||
                    remap.type == source::RemapType::Eyelid) {
                    pUI->szindex2 = ctrlIndex(remap.multiIndex);
                    handled[remap.multiIndex] = 1;
                } else {
                    pUI->szindex2 = 0;
                }
                found = true;
                break;
            }

            if (!found) {
                pUI->remaptype = fmt::FLEXCONTROLLER_REMAP_PASSTHRU;
                pUI->szindex2 = 0;

                const std::string& name = m.flexcontrollers[j].name;
                const char* right = afterPrefix(name, "right_");
                const char* left = afterPrefix(name, "left_");
                const char* nextLeft =
                    (j + 1 < numControllers)
                        ? afterPrefix(m.flexcontrollers[j + 1].name, "left_") : nullptr;
                const char* prevRight =
                    (j > 0) ? afterPrefix(m.flexcontrollers[j - 1].name, "right_") : nullptr;

                if (right && nextLeft && strcmp(right, nextLeft) == 0) {
                    g_strings.Add(buf, pUI, &pUI->sznameindex, name.c_str() + 6);
                    pUI->stereo = 1;
                    pUI->szindex0 = ctrlIndex(static_cast<int>(j) + 1); // left
                    handled[j + 1] = 1;
                    pUI->szindex1 = ctrlIndex(static_cast<int>(j)); // right
                    handled[j] = 1;
                } else if (left && prevRight && strcmp(left, prevRight) == 0) {
                    g_strings.Add(buf, pUI, &pUI->sznameindex, name.c_str() + 5);
                    pUI->stereo = 1;
                    pUI->szindex0 = ctrlIndex(static_cast<int>(j)); // left
                    handled[j] = 1;
                    pUI->szindex1 = ctrlIndex(static_cast<int>(j) - 1); // right
                    handled[j - 1] = 1;
                } else {
                    g_strings.Add(buf, pUI, &pUI->sznameindex, name.c_str());
                    pUI->stereo = 0;
                    pUI->szindex0 = ctrlIndex(static_cast<int>(j));
                    pUI->szindex1 = 0;
                    handled[j] = 1;
                }
            }

            phdr->numflexcontrollerui++;
            buf.pos += sizeof(fmt::mstudioflexcontrollerui_t);
        }
        buf.Align4();
    }

    // ik chains: chain array + ALIGN4, then per-chain link
    // arrays appended back-to-back (linkindex chain-relative)
    {
        fmt::mstudioikchain_t* pikchain = reinterpret_cast<fmt::mstudioikchain_t*>(buf.p());
        phdr->numikchains = static_cast<int32_t>(m.ikchains.size());
        phdr->ikchainindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.ikchains.size() * sizeof(fmt::mstudioikchain_t);
        buf.Align4();

        for (size_t j = 0; j < m.ikchains.size(); j++) {
            const cm::IkChain& chain = m.ikchains[j];
            g_strings.Add(buf, &pikchain[j], &pikchain[j].sznameindex, chain.name.c_str());
            pikchain[j].numlinks = 3;

            fmt::mstudioiklink_t* piklink = reinterpret_cast<fmt::mstudioiklink_t*>(buf.p());
            pikchain[j].linkindex = static_cast<int32_t>(
                buf.p() - reinterpret_cast<uint8_t*>(&pikchain[j]));
            buf.pos += 3 * sizeof(fmt::mstudioiklink_t);

            for (int i = 0; i < 3; i++) {
                piklink[i].bone = chain.link[i].bone;
                CopyV3(piklink[i].kneeDir, chain.link[i].kneeDir);
            }
        }
    }

    // autoplay locks
    {
        fmt::mstudioiklock_t* piklock = reinterpret_cast<fmt::mstudioiklock_t*>(buf.p());
        phdr->numlocalikautoplaylocks = static_cast<int32_t>(m.ikautoplaylocks.size());
        phdr->localikautoplaylockindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.ikautoplaylocks.size() * sizeof(fmt::mstudioiklock_t);
        buf.Align4();

        for (size_t j = 0; j < m.ikautoplaylocks.size(); j++) {
            piklock[j].chain = m.ikautoplaylocks[j].chain;
            piklock[j].flPosWeight = m.ikautoplaylocks[j].flPosWeight;
            piklock[j].flLocalQWeight = m.ikautoplaylocks[j].flLocalQWeight;
        }
    }

    // mouths
    {
        fmt::mstudiomouth_t* pmouth = reinterpret_cast<fmt::mstudiomouth_t*>(buf.p());
        phdr->nummouths = static_cast<int32_t>(m.mouths.size());
        phdr->mouthindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.mouths.size() * sizeof(fmt::mstudiomouth_t);
        buf.Align4();

        for (size_t j = 0; j < m.mouths.size(); j++) {
            pmouth[j].bone = m.mouths[j].bone;
            CopyV3(pmouth[j].forward, m.mouths[j].forward);
            pmouth[j].flexdesc = m.mouths[j].flexdesc;
        }
    }

    // pose parameters
    {
        fmt::mstudioposeparamdesc_t* ppose =
            reinterpret_cast<fmt::mstudioposeparamdesc_t*>(buf.p());
        phdr->numlocalposeparameters = static_cast<int32_t>(m.poseparams.size());
        phdr->localposeparamindex = static_cast<int32_t>(buf.pos);
        buf.pos += m.poseparams.size() * sizeof(fmt::mstudioposeparamdesc_t);
        buf.Align4();

        for (size_t i = 0; i < m.poseparams.size(); i++) {
            g_strings.Add(buf, &ppose[i], &ppose[i].sznameindex, m.poseparams[i].name.c_str());
            ppose[i].start = m.poseparams[i].min;
            ppose[i].end = m.poseparams[i].max;
            ppose[i].flags = m.poseparams[i].flags;
            ppose[i].loop = m.poseparams[i].loop;
        }
    }
    Report(g_mdlReport, "ik/pose    %7zu bytes", buf.pos - ikPoseStart);

    // ComputeVertAnimFixedPointScale: max |component| over
    // every flexkey vanim; wrinkle contributes only for wrinkle-type keys.
    // Header field + flag are only set when the scale isn't the 1/4096
    // default (so a no-flex model keeps its zero-filled bytes).
    float flVertAnimFixedPointScale;
    {
        float flVertAnimRange = 0.0f;
        for (const cm::FlexKey& key : m.flexkeys) {
            if (key.vanim.empty())
                continue;
            const bool bWrinkleVAnim = (key.vanimtype == fmt::STUDIO_VERT_ANIM_WRINKLE);
            for (const source::SrcVertAnim& va : key.vanim) {
                float c[6] = {va.pos.x, va.pos.y, va.pos.z,
                              va.normal.x, va.normal.y, va.normal.z};
                for (float v : c)
                    if (fabsf(v) > flVertAnimRange)
                        flVertAnimRange = fabsf(v);
                if (bWrinkleVAnim && fabsf(va.wrinkle) > flVertAnimRange)
                    flVertAnimRange = fabsf(va.wrinkle);
            }
        }

        flVertAnimFixedPointScale = 1.0f / 4096.0f;
        if (flVertAnimRange > 0.0f) {
            if (flVertAnimRange > 32767) {
                pulse::diag::Warnf("flex value too large: %.2f, max: 32767\n",
                             flVertAnimRange);
                flVertAnimFixedPointScale = 1.0f;
            } else {
                const float flTmpScale = flVertAnimRange / 32767.0f;
                if (flTmpScale > flVertAnimFixedPointScale)
                    flVertAnimFixedPointScale = flTmpScale;
            }
        }
        if (flVertAnimFixedPointScale != 1.0f / 4096.0f) {
            phdr->flags |= fmt::STUDIOHDR_FLAGS_VERT_ANIM_FIXED_POINT_SCALE;
            phdr->flVertAnimFixedPointScale = flVertAnimFixedPointScale;
        }
    }

    // running byte offsets into the FUTURE .vvd data blocks
    size_t externalVertexIndex = 0;
    size_t externalTangentsIndex = 0;

    // stock studiomdl reports eyeball and flex bytes per model as it goes
    size_t cur = buf.pos;

    for (size_t i = 0; i < m.models.size(); i++) {
        cm::Model& model = m.models[i];
        uint8_t* pModelStart = reinterpret_cast<uint8_t*>(&pmodel[i]);

        // stock studiomdl writes the model FILENAME (or $rendermesh alias); a blank model has an
        // empty filename -> name stays zeroed
        if (model.source)
            strncpy(pmodel[i].name, model.name.c_str(), sizeof(pmodel[i].name) - 1);

        int numvertices = static_cast<int>(model.vertices.size());
        pmodel[i].numvertices = numvertices;

        // one entry per output mesh - normally one per material, more where
        // BuildOutputMeshes had to split an oversized one
        const int nummeshes = static_cast<int>(model.outMeshes.size());

        fmt::mstudiomesh_t* pmesh = reinterpret_cast<fmt::mstudiomesh_t*>(buf.p());
        pmodel[i].meshindex = static_cast<int32_t>(buf.p() - pModelStart);
        buf.pos += nummeshes * sizeof(fmt::mstudiomesh_t);
        buf.Align4();

        pmodel[i].nummeshes = nummeshes;
        for (int mm = 0; mm < nummeshes; mm++) {
            const cm::OutMesh& om = model.outMeshes[mm];
            // already the post-cull table index (the compile stage remapped it).
            // Two meshes may carry the SAME material when one had to be split.
            pmesh[mm].material = om.material;
            pmesh[mm].modelindex = static_cast<int32_t>(
                pModelStart - reinterpret_cast<uint8_t*>(&pmesh[mm]));
            pmesh[mm].numvertices = om.numvertices;
            pmesh[mm].vertexoffset = om.vertexoffset;
        }

        // expected base offsets into external data
        externalVertexIndex = (externalVertexIndex + 15) & ~size_t(15);
        pmodel[i].vertexindex = static_cast<int32_t>(externalVertexIndex);
        externalVertexIndex += numvertices * sizeof(fmt::mstudiovertex_t);

        externalTangentsIndex = (externalTangentsIndex + 3) & ~size_t(3);
        pmodel[i].tangentsindex = static_cast<int32_t>(externalTangentsIndex);
        externalTangentsIndex += numvertices * sizeof(fmt::Vector3) + numvertices * sizeof(float);

        // eyeballs. sznameindex and texture are deliberately NOT written - stock studiomdl never
        // sets them, so they stay zero.
        {
            std::vector<const cm::Eyeball*> mine;
            for (const cm::Eyeball& eye : m.eyeballs)
                if (eye.model == static_cast<int>(i))
                    mine.push_back(&eye);

            fmt::mstudioeyeball_t* peyeball =
                reinterpret_cast<fmt::mstudioeyeball_t*>(buf.p());
            pmodel[i].numeyeballs = static_cast<int32_t>(mine.size());
            pmodel[i].eyeballindex = static_cast<int32_t>(buf.p() - pModelStart);
            buf.pos += mine.size() * sizeof(fmt::mstudioeyeball_t);
            buf.Align4();

            for (size_t j = 0; j < mine.size(); j++) {
                const cm::Eyeball& eye = *mine[j];

                // tag the owning mesh as a custom (eyeball) material; this is
                // what drives MESH_IS_EYES in the .vtx
                if (eye.mesh >= 0 && eye.mesh < nummeshes) {
                    pmesh[eye.mesh].materialtype = 1;
                    pmesh[eye.mesh].materialparam = static_cast<int32_t>(j);
                }

                peyeball[j].bone = eye.bone;
                CopyV3(peyeball[j].org, eye.org);
                peyeball[j].zoffset = eye.zoffset;
                peyeball[j].radius = eye.radius;
                CopyV3(peyeball[j].up, eye.up);
                CopyV3(peyeball[j].forward, eye.forward);
                peyeball[j].iris_scale = eye.iris_scale;

                for (int k = 0; k < 3; k++) {
                    peyeball[j].upperflexdesc[k] = eye.upperflexdesc[k];
                    peyeball[j].lowerflexdesc[k] = eye.lowerflexdesc[k];
                    peyeball[j].uppertarget[k] = eye.uppertarget[k];
                    peyeball[j].lowertarget[k] = eye.lowertarget[k];
                }

                peyeball[j].upperlidflexdesc = eye.upperlidflexdesc;
                peyeball[j].lowerlidflexdesc = eye.lowerlidflexdesc;
            }
            Report(g_mdlReport, "eyeballs   %7zu bytes (%d eyeballs)", buf.pos - cur,
                   pmodel[i].numeyeballs);
        }

        // move flexes into individual meshes
        for (int mm = 0; mm < nummeshes; mm++) {
            std::vector<int> numflexkeys(m.flexkeys.size(), 0);
            pmesh[mm].numflexes = 0;

            // count flex instances per mesh (vanims within the mesh's range)
            for (size_t j = 0; j < m.flexkeys.size(); j++) {
                if (m.flexkeys[j].imodel != static_cast<int>(i))
                    continue;
                for (const source::SrcVertAnim& va : m.flexkeys[j].vanim) {
                    int n = va.vertex - pmesh[mm].vertexoffset;
                    if (n >= 0 && n < pmesh[mm].numvertices) {
                        if (numflexkeys[j]++ == 0)
                            pmesh[mm].numflexes++;
                    }
                }
            }

            if (!pmesh[mm].numflexes)
                continue; // numflexes/flexindex stay zero

            pmesh[mm].flexindex = static_cast<int32_t>(
                buf.p() - reinterpret_cast<uint8_t*>(&pmesh[mm]));
            fmt::mstudioflex_t* pflex = reinterpret_cast<fmt::mstudioflex_t*>(buf.p());
            buf.pos += pmesh[mm].numflexes * sizeof(fmt::mstudioflex_t);
            buf.Align4();

            for (size_t j = 0; j < m.flexkeys.size(); j++) {
                if (!numflexkeys[j])
                    continue;
                const cm::FlexKey& key = m.flexkeys[j];

                pflex->flexdesc = key.flexdesc;
                pflex->target0 = key.target0;
                pflex->target1 = key.target1;
                pflex->target2 = key.target2;
                pflex->target3 = key.target3;
                pflex->numverts = numflexkeys[j];
                pflex->vertindex = static_cast<int32_t>(
                    buf.p() - reinterpret_cast<uint8_t*>(pflex));
                pflex->flexpair = key.flexpair;
                pflex->vertanimtype = key.vanimtype;

                bool bWrinkleVAnim = (pflex->vertanimtype == fmt::STUDIO_VERT_ANIM_WRINKLE);
                size_t nVAnimDeltaSize = bWrinkleVAnim ? sizeof(fmt::mstudiovertanim_wrinkle_t)
                                                       : sizeof(fmt::mstudiovertanim_t);

                uint8_t* pvertanim = buf.p();
                buf.pos += pflex->numverts * nVAnimDeltaSize;
                buf.Align4();

                for (const source::SrcVertAnim& va : key.vanim) {
                    int n = va.vertex - pmesh[mm].vertexoffset;
                    if (n < 0 || n >= pmesh[mm].numvertices)
                        continue;
                    auto* pva = reinterpret_cast<fmt::mstudiovertanim_t*>(pvertanim);
                    pva->index = static_cast<uint16_t>(n);
                    // float -> byte assignment truncates
                    pva->speed = static_cast<uint8_t>(255.0f * va.speed);
                    pva->side = static_cast<uint8_t>(255.0f * va.side);
                    pva->delta[0].SetFloat(va.pos.x);
                    pva->delta[1].SetFloat(va.pos.y);
                    pva->delta[2].SetFloat(va.pos.z);
                    pva->ndelta[0].SetFloat(va.normal.x);
                    pva->ndelta[1].SetFloat(va.normal.y);
                    pva->ndelta[2].SetFloat(va.normal.z);
                    if (bWrinkleVAnim) {
                        // SetWrinkleFixed (studio.h)
                        int nWrinkleDeltaInt =
                            static_cast<int>(va.wrinkle / flVertAnimFixedPointScale);
                        if (nWrinkleDeltaInt < -32767) nWrinkleDeltaInt = -32767;
                        if (nWrinkleDeltaInt > 32767) nWrinkleDeltaInt = 32767;
                        reinterpret_cast<fmt::mstudiovertanim_wrinkle_t*>(pva)->wrinkledelta =
                            static_cast<int16_t>(nWrinkleDeltaInt);
                    }
                    pvertanim += nVAnimDeltaSize;
                }
                pflex++;
            }
        }
        Report(g_mdlReport, "flexes     %7zu bytes (%d flexes)", buf.pos - cur,
               static_cast<int>(m.flexkeys.size()));
        cur = buf.pos;
    }

    buf.Align4();

    // include models ($includemodel). Only sznameindex is filled - stock studiomdl leaves
    // szlabelindex at its calloc'd zero.
    const int numinclude = static_cast<int>(m.includeModels.size());
    phdr->numincludemodels = numinclude;
    phdr->includemodelindex = static_cast<int32_t>(buf.pos);
    auto* pinclude = buf.Reserve<fmt::mstudiomodelgroup_t>(numinclude);
    for (int i = 0; i < numinclude; ++i)
        g_strings.Add(buf, &pinclude[i], &pinclude[i].sznameindex,
                      m.includeModels[i].c_str());

    // animblock group info. Entry 0 is the local pseudo-block
    // and stays zeroed; the rest are byte ranges of the .ani file.
    fmt::mstudioanimblock_t* panimblock =
        reinterpret_cast<fmt::mstudioanimblock_t*>(buf.p());
    phdr->numanimblocks = static_cast<int32_t>(g_animblocks.count);
    phdr->animblockindex = static_cast<int32_t>(buf.pos);
    buf.pos += g_animblocks.count * sizeof(fmt::mstudioanimblock_t);
    buf.Align4();

    for (size_t i = 1; i < g_animblocks.count; i++) {
        panimblock[i].datastart = static_cast<int32_t>(g_animblocks.blocks[i].start);
        panimblock[i].dataend = static_cast<int32_t>(g_animblocks.blocks[i].end);
    }

    g_strings.Add(buf, phdr, &phdr->szanimblocknameindex, g_animblocks.name.c_str());
}

// ---------------------------------------------------------------------------
// WriteTextures
// ---------------------------------------------------------------------------
void WriteTextures(Buf& buf, fmt::studiohdr_t* phdr, cm::CompiledModel& m) {
    source::MaterialTable& mats = *m.mats;
    int nummaterials = static_cast<int>(mats.materialToTexture.size());

    fmt::mstudiotexture_t* ptexture = reinterpret_cast<fmt::mstudiotexture_t*>(buf.p());
    phdr->numtextures = nummaterials;
    phdr->textureindex = static_cast<int32_t>(buf.pos);
    buf.pos += nummaterials * sizeof(fmt::mstudiotexture_t);
    for (int i = 0; i < nummaterials; i++) {
        int j = mats.materialToTexture[i];
        g_strings.Add(buf, &ptexture[i], &ptexture[i].sznameindex,
                      mats.textures[j].name.c_str());
    }
    buf.Align4();

    int32_t* cdtextureoffset = reinterpret_cast<int32_t*>(buf.p());
    phdr->numcdtextures = static_cast<int32_t>(m.cdtextures.size());
    phdr->cdtextureindex = static_cast<int32_t>(buf.pos);
    buf.pos += m.cdtextures.size() * sizeof(int32_t);
    for (size_t i = 0; i < m.cdtextures.size(); i++)
        g_strings.Add(buf, phdr, &cdtextureoffset[i], m.cdtextures[i].c_str());
    buf.Align4();

    // skin table
    phdr->skinindex = static_cast<int32_t>(buf.pos);
    phdr->numskinfamilies = m.numskinfamilies;
    phdr->numskinref = m.numskinref;
    int16_t* pref = reinterpret_cast<int16_t*>(buf.p());
    for (int i = 0; i < m.numskinfamilies; i++)
        for (int j = 0; j < m.numskinref; j++)
            *pref++ = m.skinref[i][j];
    buf.pos += static_cast<size_t>(m.numskinfamilies) * m.numskinref * sizeof(int16_t);
    buf.Align4();
}

// ---------------------------------------------------------------------------
// WriteBoneTransforms
// ---------------------------------------------------------------------------
void WriteBoneTransforms(Buf& buf, fmt::studiohdr2_t* phdr2, fmt::mstudiobone_t* pBone,
                         cm::CompiledModel& m) {
    int numbones = static_cast<int>(m.bones.size());

    // srcbonetransform: one entry per bone where its own OR its parent's srcRealign is
    // non-identity. The identity test is stock studiomdl's MatricesAreEqual (tolerance 1e-5) - the
    // unconditional RealignBones noise stays below it, so plain models still emit zero. A
    // procedural bone (jigglebone or animconstraint helper) is skipped outright - the engine drives
    // it, so there is no source transform to record.
    const pm::matrix3x4 identity;
    auto needsTransform = [&](int i) {
        if (m.bones[i].flags & fmt::BONE_ALWAYS_PROCEDURAL)
            return false;
        int nParent = m.bones[i].parent;
        return !(pm::MatricesAreEqual(identity, m.bones[i].srcRealign) &&
                 (nParent < 0 || pm::MatricesAreEqual(identity, m.bones[nParent].srcRealign)));
    };

    int nTransformCount = 0;
    for (int i = 0; i < numbones; i++)
        if (needsTransform(i))
            ++nTransformCount;

    fmt::mstudiosrcbonetransform_t* pSrcBoneTransform =
        reinterpret_cast<fmt::mstudiosrcbonetransform_t*>(buf.p());
    phdr2->numsrcbonetransform = nTransformCount;
    phdr2->srcbonetransformindex = static_cast<int32_t>(buf.pos);
    buf.pos += static_cast<size_t>(nTransformCount) * sizeof(fmt::mstudiosrcbonetransform_t);
    int bt = 0;
    for (int i = 0; i < numbones; i++) {
        if (!needsTransform(i))
            continue;

        // pre = inv(parent realign), post = own realign, so that
        // CtoW = P * C = (P * T) * (T^-1 * C) stays constant
        int nParent = m.bones[i].parent;
        if (nParent >= 0)
            CopyM(pSrcBoneTransform[bt].pretransform, pm::MatrixInvert(m.bones[nParent].srcRealign));
        else
            CopyM(pSrcBoneTransform[bt].pretransform, identity);
        CopyM(pSrcBoneTransform[bt].posttransform, m.bones[i].srcRealign);
        g_strings.Add(buf, &pSrcBoneTransform[bt], &pSrcBoneTransform[bt].sznameindex,
                      m.bones[i].name.c_str());
        ++bt;
    }
    buf.Align4();

    if (numbones > 1) {
        phdr2->linearboneindex = static_cast<int32_t>(
            buf.p() - reinterpret_cast<uint8_t*>(phdr2));
        fmt::mstudiolinearbone_t* pLinearBone = buf.Reserve<fmt::mstudiolinearbone_t>();
        pLinearBone->numbones = numbones;

        auto writeBlock = [&](int32_t* destindex, auto getField, size_t elemSize) {
            *destindex = static_cast<int32_t>(
                buf.p() - reinterpret_cast<uint8_t*>(pLinearBone));
            uint8_t* dst = buf.p();
            buf.pos += numbones * elemSize;
            buf.Align4();
            for (int i = 0; i < numbones; i++)
                getField(dst + i * elemSize, i);
        };

        writeBlock(&pLinearBone->flagsindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].flags, 4); }, 4);
        writeBlock(&pLinearBone->parentindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].parent, 4); }, 4);
        writeBlock(&pLinearBone->posindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].pos, 12); }, 12);
        writeBlock(&pLinearBone->quatindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].quat, 16); }, 16);
        writeBlock(&pLinearBone->rotindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].rot, 12); }, 12);
        writeBlock(&pLinearBone->posetoboneindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].poseToBone, 48); }, 48);
        writeBlock(&pLinearBone->posscaleindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].posscale, 12); }, 12);
        writeBlock(&pLinearBone->rotscaleindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].rotscale, 12); }, 12);
        writeBlock(&pLinearBone->qalignmentindex,
                   [&](uint8_t* d, int i) { memcpy(d, &pBone[i].qAlignment, 16); }, 16);
    }
}

// ---------------------------------------------------------------------------
// WriteBoneFlexDrivers
//
// The driver array comes first as a block, then each driver's controls are
// appended in turn - so m_nControlIndex is relative to its own driver struct
// and the control runs are interleaved after the header block, not before it.
// ---------------------------------------------------------------------------
void WriteBoneFlexDrivers(Buf& buf, fmt::studiohdr2_t* phdr2, cm::CompiledModel& m) {
    buf.Align4();

    phdr2->m_nBoneFlexDriverCount = 0;
    phdr2->m_nBoneFlexDriverIndex = 0;

    const int nDrivers = static_cast<int>(m.boneflexdrivers.size());
    if (nDrivers <= 0)
        return;

    fmt::mstudioboneflexdriver_t* pDriver =
        reinterpret_cast<fmt::mstudioboneflexdriver_t*>(buf.p());
    phdr2->m_nBoneFlexDriverCount = nDrivers;
    phdr2->m_nBoneFlexDriverIndex =
        static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(phdr2));
    buf.pos += static_cast<size_t>(nDrivers) * sizeof(fmt::mstudioboneflexdriver_t);
    buf.Align4();

    for (int i = 0; i < nDrivers; ++i) {
        const cm::BoneFlexDriver& d = m.boneflexdrivers[i];
        const int nControls = static_cast<int>(d.controls.size());

        pDriver[i].m_nBoneIndex = d.bone;
        pDriver[i].m_nControlCount = nControls;
        pDriver[i].m_nControlIndex =
            static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(&pDriver[i]));

        fmt::mstudioboneflexdrivercontrol_t* pControl =
            reinterpret_cast<fmt::mstudioboneflexdrivercontrol_t*>(buf.p());
        buf.pos += static_cast<size_t>(nControls) * sizeof(fmt::mstudioboneflexdrivercontrol_t);
        buf.Align4();

        for (int j = 0; j < nControls; ++j) {
            pControl[j].m_nFlexControllerIndex = d.controls[j].flexControllerIndex;
            pControl[j].m_nBoneComponent = d.controls[j].component;
            pControl[j].m_flMin = d.controls[j].min;
            pControl[j].m_flMax = d.controls[j].max;
        }
    }
}

// WriteBodyGroupPresets
void WriteBodyGroupPresets(Buf& buf, fmt::studiohdr2_t* phdr2, cm::CompiledModel& m) {
    buf.Align4();

    phdr2->m_nBodyGroupPresetCount = static_cast<int32_t>(m.bodygrouppresets.size());
    phdr2->m_nBodyGroupPresetIndex = 0;
    if (m.bodygrouppresets.empty())
        return;

    fmt::mstudiobodygrouppreset_t* ppreset =
        reinterpret_cast<fmt::mstudiobodygrouppreset_t*>(buf.p());
    phdr2->m_nBodyGroupPresetIndex =
        static_cast<int32_t>(buf.p() - reinterpret_cast<uint8_t*>(phdr2));
    buf.pos += m.bodygrouppresets.size() * sizeof(fmt::mstudiobodygrouppreset_t);
    buf.Align4();

    for (size_t i = 0; i < m.bodygrouppresets.size(); ++i) {
        const cm::BodyGroupPreset& p = m.bodygrouppresets[i];
        g_strings.Add(buf, &ppreset[i], &ppreset[i].sznameindex, p.name.c_str());
        ppreset[i].iValue = p.value;
        ppreset[i].iMask = p.mask;
    }
}

// AssignMeshIDs: sequential meshid across bodyparts/models
void AssignMeshIDs(Buf& buf, fmt::studiohdr_t* phdr) {
    int numMeshes = 0;
    for (int i = 0; i < phdr->numbodyparts; i++) {
        fmt::mstudiobodyparts_t* pBodyPart = reinterpret_cast<fmt::mstudiobodyparts_t*>(
            buf.start() + phdr->bodypartindex) + i;
        for (int j = 0; j < pBodyPart->nummodels; j++) {
            fmt::mstudiomodel_t* pModel = reinterpret_cast<fmt::mstudiomodel_t*>(
                reinterpret_cast<uint8_t*>(pBodyPart) + pBodyPart->modelindex) + j;
            for (int mm = 0; mm < pModel->nummeshes; mm++) {
                fmt::mstudiomesh_t* pMesh = reinterpret_cast<fmt::mstudiomesh_t*>(
                    reinterpret_cast<uint8_t*>(pModel) + pModel->meshindex) + mm;
                pMesh->meshid = numMeshes + mm;
            }
            numMeshes += pModel->nummeshes;
        }
    }
}

} // namespace pulse::writer::detail
