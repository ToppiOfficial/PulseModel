// triggerfit.h - PulseModel
//
// Smart Blend of a procedural bone (.mdlasm only). The engine averages every trigger in tolerance, so a pose only
// shows in full where no other trigger reaches. Here the authored triggers are target poses: the entry compiles to
// generated ones, spread over the driver's range and fitted so that average lands on the targets.

#ifndef PULSEMODEL_TRIGGERFIT_H
#define PULSEMODEL_TRIGGERFIT_H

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
    std::vector<std::pair<int, int>> Fit(ProceduralBone& pb, const Quaternion& driverBind, const Vector3& twistAxis);

private:
    struct Quat { double w = 1, x = 0, y = 0, z = 0; };
    struct Vec { double x = 0, y = 0, z = 0; };

    // A driver rotation to be correct at. Its wanted pose is the targets' poses mixed by `shares`.
    struct Sample {
        Quat rotation;
        double weight = 1;
        std::vector<double> shares;
    };
    // Where the generated triggers sit. It depends on the driver alone, so the bones of one entry reuse it.
    struct Layout {
        std::vector<Quat> targets;
        Quat bind;
        Vec axis;
        double twistRange = -1;

        std::vector<Sample> samples;
        std::vector<Quat> triggers;
        std::vector<std::vector<double>> triggerShares;
        std::vector<double> distances; // samples x triggers, radians
        double reach = 0;              // the farthest any sample is from its nearest trigger
    };
    struct Mixer;

    static Layout MakeLayout(std::vector<Quat> targets, const Quat& bind, const Vec& axis, double twistRange);
    static void PlaceTriggers(Layout& layout);

    Layout layout_;
};

} // namespace pulse::compile

#endif // PULSEMODEL_TRIGGERFIT_H
