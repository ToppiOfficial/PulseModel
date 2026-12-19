// jigglechains.h - PulseModel
//
// Jigglebone Chain Optimize (.mdlasm only): each chain a node holds keeps Output Bones bones at even steps from its
// root, by bone positions alone, named as the nearest chain bone and moved there with their axes kept. The removed
// bones' weights move onto them, and their jiggle values are retuned so the chain's end sways as before.

#ifndef PULSEMODEL_JIGGLECHAINS_H
#define PULSEMODEL_JIGGLECHAINS_H

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "compile.h"
#include "skeletonedit.h"
#include "source.h"

namespace pulse::source {

struct JiggleChain {
    std::size_t scope = 0;
    std::vector<std::string> bones; // root first
    std::vector<std::size_t> kept;  // ascending indices into bones; the root always stays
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

// Finds the chains of every scope on the skeleton the sources form, each bone as the first source that has it
// defines it. A jigglebone continues the chain of its parent bone when that is a jigglebone of the same scope; a bone
// with two or more such children ends its chain, and each child starts its own.
bool PlanJiggleChains(const std::vector<const Source*>& sources, const std::vector<compile::JiggleChainScope>& scopes,
                      const std::vector<compile::JiggleBone>& jiggles, JiggleChainPlan& plan, std::string* err);

// The skeleton edit steps that apply the plan to one source: each kept bone it has moved to its place (Realign Bone,
// origin only), then removed bones split onto the kept bones around them by position (Split Linear To), onto the one
// kept bone it has (Merge To) or onto their nearest kept ancestor (Collapse). Bones the source lacks are left out.
std::vector<EditSkeletonOperation> JiggleChainOperations(const Source& src, const JiggleChainPlan& plan);

// Drops the jigglebones of removed bones and puts the retuned values on the kept ones.
void RetuneJiggleChains(const JiggleChainPlan& plan, std::vector<compile::JiggleBone>& jiggles);

} // namespace pulse::source

#endif // PULSEMODEL_JIGGLECHAINS_H
