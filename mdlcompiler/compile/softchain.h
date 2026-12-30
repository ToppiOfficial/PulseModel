// softchain.h - PulseModel
//
// Jigglebone Chain (.mdlasm only): the root bones and every bone below them become jigglebones that swing as one soft
// chain. The settings describe the whole chain; each bone gets its values from its place between the root and the tips.
// Several root bones are branches of one chain, like the bones right below a single root that is held still.
//
// The engine bends a jigglebone from its already bent parent, so wobble, droop and limits are shared out along each
// branch: the same settings swing a chain the same way however many bones it has.

#ifndef PULSEMODEL_SOFTCHAIN_H
#define PULSEMODEL_SOFTCHAIN_H

#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "compile/compile.h"
#include "source/source.h"

namespace pulse::source {

struct JiggleChainPlan;

struct SoftChainBone {
    std::string name;
    int parent = -1;     // index in the layout, always an earlier bone; -1 starts the chain
    float place = 0.0f;  // 0 at the start of the chain, 1 where every branch ends
    float part = 0.0f;   // how much of its branch the bone covers, on the scale of `place`
    float along = 0.0f;  // distance down the chain
    float reach = 0.0f;  // distance the bone covers: to the bones after it, or one average gap at a tip
    bool jiggles = true; // false when the bone has a jigglebone, procedural bone or IK chain of its own
    Vector3 end{};       // for a tip, the way from the bone to where it ends; zero when the skeleton does not say
};

struct SoftChainLayout {
    std::size_t chain = 0; // index of its SoftChain
    std::vector<SoftChainBone> bones;
};

struct SoftChainPlan {
    std::vector<SoftChainLayout> layouts;

    // Chains that do nothing and why.
    struct Note {
        std::size_t chain = 0;
        std::string text;
    };
    std::vector<Note> warnings;
};

// Finds the bones of every chain on the skeleton the sources form, each bone as the first source that has it defines
// it. `parents` are the bone definitions in order, each a bone and its parent, which win over the sources. `taken`
// names the bones with an entry of their own.
//
// A chain stops where another chain starts. A bone with no weight on it or below it is left out, so it still
// collapses; it only marks where the bone before it ends.
SoftChainPlan PlanSoftChains(const std::vector<const Source*>& sources,
                             const std::vector<std::pair<std::string, std::string>>& parents,
                             const std::vector<compile::SoftChain>& chains, const std::vector<std::string>& taken);

// What is left at `t` of the way from full, 0, to nothing, 1.
float Falloff(compile::FalloffShape shape, float t);

// The value of a curve at a place. It never swings past its points, and goes on flat before the first and after the last.
float CurveValue(std::vector<compile::FalloffPoint> points, float place);

// How much of the yaw and pitch limits holds at a place: 1 is all of them, 0 leaves the bones there free.
float SoftChainHold(const compile::SoftChain& chain, float place);

// How heavy the chain is at a place, 1 outside the heavy region.
float SoftChainMass(const compile::SoftChain& chain, float place);

// The values every bone of the layout gets, in its order, the bones that do not jiggle included.
std::vector<compile::JiggleBone> SoftChainJiggles(const compile::SoftChain& chain, const SoftChainLayout& layout);

// A bone's rest frame on the finished skeleton, or nothing for a bone that is gone.
using BoneFrames = std::function<std::optional<matrix3x4>(const std::string&)>;

// The frame every bone of the layout gets when the chain is aligned: Z points down the chain, to the bones after it, for
// a tip to its end or straight on from the bone before it. The first bone turns the shortest way and the others follow
// its roll, so yaw and pitch mean the same side all along the chain. Nothing for a bone that is gone.
std::vector<std::optional<matrix3x4>> AlignedSoftChain(const SoftChainLayout& layout, const BoneFrames& frameOf);

// The frame turned the shortest way, so its Z axis points along `direction`, which has length 1.
matrix3x4 AimAlong(const matrix3x4& frame, const Vector3& direction);

// The frame of a jigglebone turned the shortest way, so its Z axis points where `tip` did. X keeps Y, and Y and -Z
// keep X.
matrix3x4 TipAlongZ(const matrix3x4& frame, compile::TipAxis tip);

// The frames Align Chain gives the bones of the chains that have it on, by lowercase name, on the skeleton the sources
// form, with the tips of `jiggles` turned onto Z.
std::map<std::string, matrix3x4> AlignedFrames(const std::vector<const Source*>& sources,
                                               const std::vector<compile::JiggleBone>& jiggles,
                                               const std::vector<compile::SoftChain>& chains,
                                               const std::vector<SoftChainLayout>& layouts);

// The scopes with the bones of the chains each one reduces, and which of them start a branch.
std::vector<compile::JiggleChainScope> ScopesWithSoftChains(std::vector<compile::JiggleChainScope> scopes,
                                                            const std::vector<compile::SoftChain>& chains,
                                                            const std::vector<SoftChainLayout>& layouts);

// The layout with the bones the plan keeps, where it moves them. `sources` are those the plan was made from.
SoftChainLayout ReducedSoftChain(const SoftChainLayout& layout, const JiggleChainPlan& plan,
                                 const std::vector<const Source*>& sources);

// Whether two frames of one bone differ in their rotation.
bool TurnsBone(const matrix3x4& frame, const matrix3x4& aligned);

// What is wrong with the axes of the chain's bones on the finished skeleton: a Z axis, which the engine swings, that
// points away from the chain, and with a yaw or pitch limit a roll that makes its sides differ along the chain.
std::vector<std::string> SoftChainAxisWarnings(const compile::SoftChain& chain, const SoftChainLayout& layout,
                                               const BoneFrames& frameOf);

} // namespace pulse::source

#endif // PULSEMODEL_SOFTCHAIN_H
