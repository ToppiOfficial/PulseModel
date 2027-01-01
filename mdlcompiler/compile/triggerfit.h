// triggerfit.h - PulseModel
//
// Smart Blend of a procedural bone (.mdlasm only). The engine averages every trigger in tolerance. The authored
// triggers are target poses here, and the entry compiles to generated ones over the driver's range, each with a pose
// and a tolerance fitted so that average reaches the targets and moves evenly between them.

#ifndef PULSEMODEL_TRIGGERFIT_H
#define PULSEMODEL_TRIGGERFIT_H

#include <array>
#include <cstddef>
#include <utility>
#include <vector>

#include "compile/compile.h"

namespace pulse::compile {

class TriggerFitter {
public:
    // Replaces the triggers of `pb`, absolute parent-relative poses, with fitted ones; the first keeps its driver
    // rotation. `driverBind` is the driver's rest rotation in its parent, and `twistAxis` the driver's own axis,
    // whose turn within `pb.twistRange` does not change the pose.
    // Returns the numbers of the triggers that point the driver the same way with different poses, which are averaged.
    static std::vector<std::pair<int, int>> Fit(ProceduralBone& pb, const Quaternion& driverBind,
                                                const Vector3& twistAxis);

private:
    struct Quat { double w = 1, x = 0, y = 0, z = 0; };
    struct Vec { double x = 0, y = 0, z = 0; };

    // A helper pose: the rotation's four values, w first, then the position's three.
    using Pose = std::array<double, 7>;

    // A driver rotation to be correct at. Its wanted pose is the targets' poses mixed by `shares`.
    struct Sample {
        Quat rotation;
        double weight = 1;
        std::vector<double> shares;
    };
    // Where the generated triggers sit. It depends on the driver alone.
    struct Layout {
        std::vector<Quat> targets;
        std::vector<Sample> samples;
        std::vector<Quat> triggers;
        std::vector<std::vector<double>> triggerShares;
        std::vector<double> distances; // samples x triggers, radians
        double reach = 0;              // the farthest any sample is from its nearest trigger
    };
    struct Mixer;
    class Solver;

    static Layout MakeLayout(std::vector<Quat> targets, const Quat& bind, const Vec& axis, double twistRange);
    static void PlaceTriggers(Layout& layout);
};

} // namespace pulse::compile

#endif // PULSEMODEL_TRIGGERFIT_H
