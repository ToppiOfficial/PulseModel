// jigglechains.h - PulseModel
//
// Jigglebone Chain Optimize (.mdlasm only): each chain a node holds keeps Output Bones bones at even steps from its
// root, by bone positions alone, named as the nearest chain bone and moved there with their axes kept. The chain's
// weights move onto them, and their jiggle values are fitted by swinging both chains, so the mesh moves as before.
//
// With Merge Branches a chain that forks becomes one: the kept bones run through the middle of its branches, and every
// branch hands its weight to the kept bones as far down the chain as its own. So do the branches of a Jigglebone Chain
// that start at a root held still.

#ifndef PULSEMODEL_JIGGLECHAINS_H
#define PULSEMODEL_JIGGLECHAINS_H

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "compile/compile.h"
#include "source/skeletonedit.h"
#include "source/source.h"

namespace pulse::source {

struct JiggleChain {
    std::size_t scope = 0;
    std::vector<std::string> bones; // each after its parent; a merged chain can start with several
    std::vector<std::size_t> kept;  // ascending indices into bones; one that starts the chain always stays
    std::vector<std::vector<float>> shares; // per bone, how much of its weight each kept bone takes; sums to 1
    std::optional<Vector3> mergedEnd;       // where the chain ends when it had branches to merge
};

struct JiggleChainPlan {
    std::vector<JiggleChain> chains;

    // A bone whose frame changes: a removed bone, or a kept bone moved to its place. `bone` is the kept bone that
    // carries it now (a kept bone carries itself) and `offset` its old bind in that bone's new frame,
    // inv(new kept bind) * old bind, which keeps what hangs from it in place.
    struct Moved {
        std::string bone;
        matrix3x4 offset;
        bool removed = false;
        bool merged = false; // on a branch merged into the chain, so `bone` is not above it on the skeleton
    };
    // Keyed by lowercase bone name.
    std::map<std::string, Moved> moved;
    // The children of each moved bone on the skeleton the plan was made from, by the moved bone's lowercase name.
    std::map<std::string, std::vector<std::string>> children;
    // Kept bones away from their place: the world position they move to, by lowercase bone name.
    std::map<std::string, Vector3> placed;
    // The retuned jigglebone of every kept bone.
    std::vector<compile::JiggleBone> retuned;

    // Chains left as they are because they are not longer than their Output Bones.
    struct Note {
        std::size_t scope = 0;
        std::string text;
    };
    std::vector<Note> warnings;

    const Moved* Find(const std::string& bone) const;
    bool Removes(const std::string& bone) const;
};

// Finds the chains of every scope on the skeleton the sources form; the first source that has a bone defines it. A bone
// swings in its `turned` frame (softchain.h AlignedFrames), or else with its tip turned onto Z. `sourceToModel` stands the
// skeleton up as the finished model does (Z up), for gravity.
//
// A jigglebone continues the chain of its parent bone when that is a jigglebone of the same scope; a bone with two or
// more such children ends its chain, and each child starts its own. A scope that merges branches keeps them in one chain.
bool PlanJiggleChains(const std::vector<const Source*>& sources, const std::vector<compile::JiggleChainScope>& scopes,
                      const std::vector<compile::JiggleBone>& jiggles, const std::map<std::string, matrix3x4>& turned,
                      const matrix3x4& sourceToModel, JiggleChainPlan& plan, std::string* err);

// Moves the weight each vertex of one source has on the chains onto their kept bones. Runs before
// JiggleChainOperations, which removes the bones it empties.
void MoveJiggleChainWeights(Source& src, const JiggleChainPlan& plan);

// The skeleton edit steps that apply the plan to one source: each kept bone it has moves to its place (Realign Bone,
// origin only), what hangs from a merged branch goes to its kept bone (Set Parent), then its removed bones go (Collapse).
std::vector<EditSkeletonOperation> JiggleChainOperations(const Source& src, const JiggleChainPlan& plan);

// Drops the jigglebones of removed bones and puts the retuned values on the kept ones.
void RetuneJiggleChains(const JiggleChainPlan& plan, std::vector<compile::JiggleBone>& jiggles);

} // namespace pulse::source

#endif // PULSEMODEL_JIGGLECHAINS_H
