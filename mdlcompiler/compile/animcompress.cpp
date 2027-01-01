// animcompress.cpp - animation blocks and stream compression.

#include "compile/stages.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace pulse::compile::detail {

// ---------------------------------------------------------------------------
// Per-animation demand-loading policy. Decided here so
// the writer only reads the resolved per-animation flags. With no
// $animblocksize every clip is local; a single-frame clip is too, unless an
// explicit $bonesaveframe list says the zero-frame cache matters.
// ---------------------------------------------------------------------------
void ResolveAnimBlockPolicy(Ctx& ctx) {
    const CompileInput& in = *ctx.in;
    const bool blocks = in.animblocksize != 0;
    for (Anim& a : ctx.out->anims) {
        if (!blocks || (in.boneSaveFrames.empty() && a.numframes == 1))
            a.disableAnimblocks = true;
        else if (in.noAnimblockStall)
            a.isFirstSectionLocal = true;

        if (a.numNostallFrames == 0.0f)
            a.numNostallFrames = a.fps * in.preloadTime;
    }
}

bool IsBoneScaled(const Vector3& scale) {
    constexpr float kMinDifference = 0.001f;
    return std::fabs(scale.x - 1.0f) >= kMinDifference ||
           std::fabs(scale.y - 1.0f) >= kMinDifference ||
           std::fabs(scale.z - 1.0f) >= kMinDifference;
}

static int16_t QuantizeScale(float scale) {
    const float steps = std::round((scale - 1.0f) / STUDIO_ANIM_SCALE_STEP);
    return static_cast<int16_t>(std::clamp(steps, -32768.0f, 32767.0f));
}

// ---------------------------------------------------------------------------
// CompressAnimations
// ---------------------------------------------------------------------------
void CompressAnimations(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    int numbones = static_cast<int>(m.bones.size());

    // Per bone and channel (3 position, 3 rotation): the 16-bit scale that covers every value
    // the animations take, and for position the bone's absolute range of travel.
    for (int j = 0; j < numbones; j++) {
        auto& bone = m.bones[j];

        for (int channel = 0; channel < 6; channel++) {
            const bool isPosition = channel < 3;
            const int axis = channel % 3;
            const float rest = isPosition ? (&bone.pos.x)[axis] : (&bone.rot.x)[axis];

            float lo = isPosition ? -128.0f : static_cast<float>(-kPiD / 8.0);
            float hi = isPosition ? 128.0f : static_cast<float>(kPiD / 8.0);
            float travelLo = rest, travelHi = rest;

            for (Anim& a : m.anims) {
                const bool isDelta = (a.flags & STUDIO_DELTA) != 0;

                for (int n = 0; n < a.numframes; n++) {
                    const src::SrcBonePose& pose = a.sanim[n][j];
                    const float raw = isPosition ? (&pose.pos.x)[axis] : (&pose.rot.x)[axis];
                    float v = isDelta ? raw : raw - rest;

                    if (isPosition) {
                        if (!isDelta) {
                            travelLo = std::min(travelLo, raw);
                            travelHi = std::max(travelHi, raw);
                        }
                    } else {
                        // fold into [-pi, pi) with the double-precision step
                        while (v >= kPiD)
                            v = static_cast<float>(v - kPiD * 2);
                        while (v < -kPiD)
                            v = static_cast<float>(v + kPiD * 2);
                    }
                    lo = std::min(lo, v);
                    hi = std::max(hi, v);
                }
            }

            float scale = 1.0f / 32.0f;
            if (lo < hi)
                scale = (-lo > hi) ? lo / -32768.0f : hi / 32767.0f;

            if (isPosition) {
                (&bone.posscale.x)[axis] = scale;
                (&bone.posrange.x)[axis] = travelHi - travelLo;
            } else {
                (&bone.rotscale.x)[axis] = scale;
            }
        }
    }

    // reduce animations
    for (Anim& panim : m.anims) {
        int iSectionFrames = panim.numframes;
        if (panim.numframes >= ctx.in->minSectionFrameLimit) {
            iSectionFrames = ctx.in->sectionFrames;
            panim.sectionframes = ctx.in->sectionFrames;
            panim.numsections = panim.numframes / panim.sectionframes + 2;
        } else {
            panim.sectionframes = 0;
            panim.numsections = 1;
        }

        panim.anim.assign(panim.numsections, std::vector<AnimChannels>(numbones));

        std::vector<char> scaled(numbones, 0);
        for (int n = 0; n < panim.numframes; n++)
            for (int j = 0; j < numbones; j++)
                if (IsBoneScaled(panim.sanim[n][j].scale))
                    scaled[j] = 1;

        for (int w = 0; w < panim.numsections; w++) {
            int iStartFrame = w * iSectionFrames;
            int iEndFrame = (w + 1) * iSectionFrames;
            if (iStartFrame > panim.numframes - 1) iStartFrame = panim.numframes - 1;
            if (iEndFrame > panim.numframes - 1) iEndFrame = panim.numframes - 1;

            for (int j = 0; j < numbones; j++) {
                AnimChannels& channels = panim.anim[w][j];

                // a procedural bone (jigglebone or animconstraint helper) is
                // driven by the engine, so it carries no animation data at all
                //
                if (m.bones[j].flags & BONE_ALWAYS_PROCEDURAL)
                    continue;

                if (panim.weight[j] < 0.001f)
                    continue;

                if (scaled[j])
                    panim.flags |= STUDIO_BONESCALE;

                for (int k = 0; k < (scaled[j] ? 9 : 6); k++) {
                    std::vector<int16_t> value(iEndFrame - iStartFrame + 1);
                    int n;
                    for (n = 0; n <= iEndFrame - iStartFrame; n++) {
                        const src::SrcBonePose& srcdata = panim.sanim[n + iStartFrame][j];
                        const float* pos = &srcdata.pos.x;
                        const float* rot = &srcdata.rot.x;
                        const float* bpos = &m.bones[j].pos.x;
                        const float* brot = &m.bones[j].rot.x;
                        const float* pscale = &m.bones[j].posscale.x;
                        const float* rscale = &m.bones[j].rotscale.x;
                        if (k < 3) {
                            if (panim.flags & STUDIO_DELTA) {
                                value[n] = static_cast<int16_t>(pos[k] / pscale[k]);
                                float r = panim.posweight[j] / panim.weight[j];
                                value[n] = static_cast<int16_t>(value[n] * r);
                            } else {
                                value[n] = static_cast<int16_t>((pos[k] - bpos[k]) / pscale[k]);
                            }
                        } else if (k >= 6) {
                            value[n] = QuantizeScale((&srcdata.scale.x)[k - 6]);
                        } else {
                            float v;
                            if (panim.flags & STUDIO_DELTA)
                                v = rot[k - 3];
                            else
                                v = rot[k - 3] - brot[k - 3];
                            // double-op wrap, see ClipRotations
                            while (v >= kPiD)
                                v = static_cast<float>(v - kPiD * 2);
                            while (v < -kPiD)
                                v = static_cast<float>(v + kPiD * 2);
                            value[n] = static_cast<int16_t>(v / rscale[k - 3]);
                        }
                    }

                    // build the RLE
                    std::vector<uint16_t> data(value.size() * 2 + 2, 0);
                    size_t pcount = 0;
                    size_t pvalue = 1;
                    auto valid = [&](size_t idx) -> uint8_t { return data[idx] & 0xFF; };
                    auto total = [&](size_t idx) -> uint8_t { return (data[idx] >> 8) & 0xFF; };
                    auto setValid = [&](size_t idx, uint8_t v) {
                        data[idx] = static_cast<uint16_t>((data[idx] & 0xFF00) | v);
                    };
                    auto setTotal = [&](size_t idx, uint8_t v) {
                        data[idx] = static_cast<uint16_t>((data[idx] & 0x00FF) | (v << 8));
                    };

                    setValid(pcount, 1);
                    setTotal(pcount, 1);
                    data[pvalue] = static_cast<uint16_t>(value[0]);
                    pvalue++;

                    for (int mm = 1; mm < n; mm++) {
                        if (total(pcount) == 255) {
                            pcount = pvalue;
                            pvalue = pcount + 1;
                            setValid(pcount, valid(pcount) + 1);
                            data[pvalue] = static_cast<uint16_t>(value[mm]);
                            pvalue++;
                        } else if ((value[mm] != value[mm - 1]) ||
                                   ((total(pcount) == valid(pcount)) &&
                                    ((mm < n - 1) && value[mm] != value[mm + 1]))) {
                            if (total(pcount) != valid(pcount)) {
                                pcount = pvalue;
                                pvalue = pcount + 1;
                            }
                            setValid(pcount, valid(pcount) + 1);
                            data[pvalue] = static_cast<uint16_t>(value[mm]);
                            pvalue++;
                        }
                        setTotal(pcount, total(pcount) + 1);
                    }

                    channels.num[k] = static_cast<int>(pvalue);
                    if (channels.num[k] == 2 && value[0] == 0) {
                        channels.num[k] = 0;
                    } else {
                        channels.data[k].assign(data.begin(), data.begin() + pvalue);
                    }
                }
            }
        }

        if (panim.numsections == 1)
            panim.sectionframes = 0;
    }

    for (Sequence& seq : m.sequences)
        for (int a : seq.animIndices)
            if (a >= 0)
                seq.flags |= m.anims[a].flags & STUDIO_BONESCALE;
}

// ---------------------------------------------------------------------------
// CompressSingle + CompressIKErrors: quantize + RLE the ik error
// streams. Same RLE as bone animation but NO drop-if-zero rule and a widening
// clamp window (pos +-128, rot +-pi/8).
// ---------------------------------------------------------------------------
static void CompressSingle(AnimStream& stream) {
    if (stream.error.empty())
        return;

    int numerror = static_cast<int>(stream.error.size());
    for (int k = 0; k < 6; k++) {
        float minv, maxv, scale;
        RadianEuler ang;

        if (k < 3) {
            minv = -128.0f;
            maxv = 128.0f;
        } else {
            minv = static_cast<float>(-kPiD / 8.0);
            maxv = static_cast<float>(kPiD / 8.0);
        }

        for (int n = 0; n < numerror; n++) {
            float v = 0.0f;
            if (k < 3) {
                v = (&stream.error[n].pos.x)[k];
            } else {
                pm::QuaternionAngles(stream.error[n].q, ang);
                v = (&ang.x)[k - 3];
                // double-op wrap, see ClipRotations
                while (v >= kPiD)
                    v = static_cast<float>(v - kPiD * 2);
                while (v < -kPiD)
                    v = static_cast<float>(v + kPiD * 2);
            }
            if (v < minv) minv = v;
            if (v > maxv) maxv = v;
        }

        if (minv < maxv) {
            if (-minv > maxv)
                scale = minv / -32768.0f;
            else
                scale = maxv / 32767.0f;
        } else {
            scale = 1.0f / 32.0f;
        }
        stream.scale[k] = scale;

        std::vector<int16_t> value(numerror);
        for (int n = 0; n < numerror; n++) {
            if (k < 3) {
                value[n] = static_cast<int16_t>((&stream.error[n].pos.x)[k] / stream.scale[k]);
            } else {
                pm::QuaternionAngles(stream.error[n].q, ang);
                float v = (&ang.x)[k - 3];
                // double-op wrap, see ClipRotations
                while (v >= kPiD)
                    v = static_cast<float>(v - kPiD * 2);
                while (v < -kPiD)
                    v = static_cast<float>(v + kPiD * 2);
                value[n] = static_cast<int16_t>(v / stream.scale[k]);
            }
        }

        // RLE (same word encoding as the bone-anim compressor)
        std::vector<uint16_t> data(value.size() * 2 + 2, 0);
        size_t pcount = 0;
        size_t pvalue = 1;
        auto valid = [&](size_t idx) -> uint8_t { return data[idx] & 0xFF; };
        auto total = [&](size_t idx) -> uint8_t { return (data[idx] >> 8) & 0xFF; };
        auto setValid = [&](size_t idx, uint8_t v) {
            data[idx] = static_cast<uint16_t>((data[idx] & 0xFF00) | v);
        };
        auto setTotal = [&](size_t idx, uint8_t v) {
            data[idx] = static_cast<uint16_t>((data[idx] & 0x00FF) | (v << 8));
        };

        setValid(pcount, 1);
        setTotal(pcount, 1);
        data[pvalue] = static_cast<uint16_t>(value[0]);
        pvalue++;

        int n = numerror;
        for (int mm = 1; mm < n; mm++) {
            if (total(pcount) == 255) {
                pcount = pvalue;
                pvalue = pcount + 1;
                setValid(pcount, valid(pcount) + 1);
                data[pvalue] = static_cast<uint16_t>(value[mm]);
                pvalue++;
            } else if ((value[mm] != value[mm - 1]) ||
                       ((total(pcount) == valid(pcount)) &&
                        ((mm < n - 1) && value[mm] != value[mm + 1]))) {
                if (total(pcount) != valid(pcount)) {
                    pcount = pvalue;
                    pvalue = pcount + 1;
                }
                setValid(pcount, valid(pcount) + 1);
                data[pvalue] = static_cast<uint16_t>(value[mm]);
                pvalue++;
            }
            setTotal(pcount, total(pcount) + 1);
        }

        stream.numanim[k] = static_cast<int>(pvalue);
        stream.data[k].assign(data.begin(), data.begin() + pvalue);
    }
}

void CompressIKErrors(Ctx& ctx) {
    CompiledModel& m = *ctx.out;
    for (Anim& panim : m.anims) {
        for (IkRule& rule : panim.ikrules)
            if (!rule.errorData.error.empty())
                CompressSingle(rule.errorData);
        for (LocalHierarchy& rule : panim.localhierarchy)
            if (!rule.localData.error.empty())
                CompressSingle(rule.localData);
    }
}

} // namespace pulse::compile::detail
