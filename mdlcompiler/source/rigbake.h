// rigbake.h - PulseMDL
//
// The bake to rig step of a Skeleton Edit: rigs the vertices of the selected bones, such as the chains of a coat, to
// the body bones they cover, and fits the bones left at the ends of the chains to the result.

#ifndef PULSEMDL_RIGBAKE_H
#define PULSEMDL_RIGBAKE_H

#include <vector>

#include "source/source.h"

namespace pulse::source {

struct RigBakeSettings {
    std::vector<int> targets; // the body bones, none of them selected
    float smoothness = 0.6f;  // 0 = hard cut at each joint, 1 = blends over twice the shorter bone on both sides
    float reach = 1.5f;       // how far above itself a remaining bone blends, in lengths of the bone it hung from
    bool moveRemaining = true;
};

// A bone whose parent is baked away: the target it hangs from afterwards and its new origin.
struct RemainingBone {
    int bone = -1;
    int parent = -1;
    Vector3 origin{};
};

// Moves every weight of the selected bones to the targets and the remaining bones. The skeleton is left as it is: the
// result says what the caller has to do with the remaining bones before it removes the selected ones.
std::vector<RemainingBone> BakeRigWeights(Source& src, const std::vector<char>& selected,
                                          const RigBakeSettings& settings);

} // namespace pulse::source

#endif // PULSEMDL_RIGBAKE_H
