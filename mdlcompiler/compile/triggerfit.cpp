// triggerfit.cpp - Smart Blend of a procedural bone. See triggerfit.h.

#include "compile/triggerfit.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <utility>

#include "pulselimits.h"

namespace pulse::compile {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegree = kPi / 180.0;

// Directions tested over the whole sphere, about 6 degrees apart, and how far past the targets they still count.
constexpr int kDirections = 1500;
constexpr double kMargin = 10 * kDegree;
// The widest step between two sampled twists.
constexpr double kTwistStep = 20 * kDegree;
// How much more a target counts than any other sample.
constexpr double kTargetWeight = 1000;
// Pulls each trigger toward the wanted pose at its own place, so a fit cannot swing between neighbors.
constexpr double kStiffness = 3e-2;
constexpr int kSpreadPasses = 8;
// Shared tolerances tried, as multiples of the layout's reach. Below 1 the samples would have gaps.
constexpr double kReaches[] = {1.35, 1.5, 1.7, 1.9, 2.2};
// The search for a tolerance per trigger: where it starts, as a multiple of the shared one, its rounds, and the first
// and widest step of a tolerance, as a change of its logarithm.
constexpr double kWiderStart = 1.4;
constexpr int kBalanceRounds = 20;
constexpr double kFirstStep = 0.15;
constexpr double kWidestStep = 0.5;
constexpr double kSmallestReach = 10 * kDegree;
// Targets whose driver directions or poses are this close count as equal.
constexpr double kSameTarget = 1 * kDegree;
constexpr double kSamePosition = 1e-2;
// Triggers closer than this are the same one.
constexpr double kSamePlace = 1e-3;
// A reference this far from a target would make the shortest turn to it ambiguous.
constexpr double kFarthestTurn = 135 * kDegree;

template <typename V>
double Dot3(const V& a, const V& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

template <typename V>
V Cross(const V& a, const V& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

template <typename V>
double Length(const V& v) { return std::sqrt(Dot3(v, v)); }

template <typename V>
V Scaled(const V& v, double s) { return {v.x * s, v.y * s, v.z * s}; }

template <typename V>
double AngleBetween(const V& a, const V& b) { return std::acos(std::clamp(Dot3(a, b), -1.0, 1.0)); }

template <typename Q>
double Dot4(const Q& a, const Q& b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }

template <typename Q>
Q Normalized(const Q& q) {
    const double length = std::sqrt(Dot4(q, q));
    if (length < 1e-12) return {};
    return {q.w / length, q.x / length, q.y / length, q.z / length};
}

template <typename Q>
Q Conjugate(const Q& q) { return {q.w, -q.x, -q.y, -q.z}; }

template <typename Q>
Q Multiply(const Q& a, const Q& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

template <typename Q, typename V>
V Rotate(const Q& q, const V& v) {
    const V u{q.x, q.y, q.z};
    const V t = Scaled(Cross(u, v), 2.0);
    const V s = Cross(u, t);
    return {v.x + q.w * t.x + s.x, v.y + q.w * t.y + s.y, v.z + q.w * t.z + s.z};
}

// The engine's trigger distance: the angle of the turn between two rotations.
template <typename Q>
double TurnBetween(const Q& a, const Q& b) { return 2 * std::acos(std::clamp(std::fabs(Dot4(a, b)), 0.0, 1.0)); }

template <typename Q, typename V>
Q FromTurn(const V& turn) {
    const double angle = Length(turn);
    const double s = angle > 1e-9 ? std::sin(angle / 2) / angle : 0.5;
    return {std::cos(angle / 2), turn.x * s, turn.y * s, turn.z * s};
}

template <typename V, typename Q>
V ToTurn(Q q) {
    if (q.w < 0) q = {-q.w, -q.x, -q.y, -q.z};
    const V v{q.x, q.y, q.z};
    const double length = Length(v);
    return Scaled(v, length > 1e-9 ? 2 * std::atan2(length, q.w) / length : 2.0);
}

// The shortest turn from one direction to another.
template <typename Q, typename V>
Q ShortestTurn(const V& from, const V& to) {
    const double w = 1 + Dot3(from, to);
    if (w > 1e-9) {
        const V c = Cross(from, to);
        return Normalized(Q{w, c.x, c.y, c.z});
    }

    const V side = std::fabs(from.x) < 0.9 ? Cross(from, V{1, 0, 0}) : Cross(from, V{0, 1, 0});
    return Normalized(Q{0, side.x, side.y, side.z});
}

// The directions between the targets: each target, the arcs joining two of them and the triangles of three,
// all widened by the margin.
template <typename V>
class Range {
public:
    explicit Range(const std::vector<V>& targets) : targets_(targets) {
        const std::size_t count = targets.size();
        for (std::size_t a = 0; a < count; ++a)
            for (std::size_t b = a + 1; b < count; ++b) AddArc(targets[a], targets[b]);

        for (std::size_t a = 0; a < count; ++a)
            for (std::size_t b = a + 1; b < count; ++b)
                for (std::size_t c = b + 1; c < count; ++c) AddTriangle(targets[a], targets[b], targets[c]);
    }

    bool Holds(const V& d) const {
        const auto near = [&](const V& target) { return AngleBetween(d, target) <= kMargin; };
        const auto onArc = [&](const std::array<V, 3>& arc) {
            return std::fabs(std::asin(std::clamp(Dot3(d, arc[0]), -1.0, 1.0))) <= kMargin &&
                   Dot3(d, arc[1]) >= 0 && Dot3(d, arc[2]) >= 0;
        };
        const auto inside = [&](const std::array<V, 3>& sides) {
            return std::all_of(sides.begin(), sides.end(), [&](const V& side) { return Dot3(d, side) >= 0; });
        };
        return std::any_of(targets_.begin(), targets_.end(), near) ||
               std::any_of(arcs_.begin(), arcs_.end(), onArc) ||
               std::any_of(triangles_.begin(), triangles_.end(), inside);
    }

private:
    // The arc's plane, then the planes that end it at `a` and at `b`.
    void AddArc(const V& a, const V& b) {
        const V normal = Cross(a, b);
        const double length = Length(normal);
        if (length < 1e-4) return;

        const V plane = Scaled(normal, 1 / length);
        arcs_.push_back({plane, Cross(plane, a), Cross(b, plane)});
    }

    void AddTriangle(const V& a, const V& b, const V& c) {
        const double volume = Dot3(a, Cross(b, c));
        if (std::fabs(volume) < 1e-5) return;

        const double side = volume > 0 ? 1 : -1;
        triangles_.push_back({Scaled(Cross(b, c), side), Scaled(Cross(c, a), side), Scaled(Cross(a, b), side)});
    }

    std::vector<V> targets_;
    std::vector<std::array<V, 3>> arcs_, triangles_;
};

// Solves the symmetric positive system `a` x = `b` in place, for every column of `b`.
template <std::size_t Columns>
void SolveSymmetric(std::vector<double>& a, std::vector<std::array<double, Columns>>& b) {
    const std::size_t n = b.size();
    for (std::size_t j = 0; j < n; ++j) {
        for (std::size_t i = j; i < n; ++i) {
            double sum = a[i * n + j];
            for (std::size_t k = 0; k < j; ++k) sum -= a[i * n + k] * a[j * n + k];
            a[i * n + j] = i == j ? std::sqrt(std::max(sum, 1e-12)) : sum / a[j * n + j];
        }
    }

    for (std::size_t c = 0; c < Columns; ++c) {
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t k = 0; k < i; ++k) b[i][c] -= a[i * n + k] * b[k][c];
            b[i][c] /= a[i * n + i];
        }
        for (std::size_t i = n; i-- > 0;) {
            for (std::size_t k = i + 1; k < n; ++k) b[i][c] -= a[k * n + i] * b[k][c];
            b[i][c] /= a[i * n + i];
        }
    }
}

// Inverts a small general matrix by elimination with pivoting.
std::vector<double> Inverted(std::vector<double> a, std::size_t n) {
    std::vector<double> inverse(n * n, 0.0);
    for (std::size_t i = 0; i < n; ++i) inverse[i * n + i] = 1;

    for (std::size_t column = 0; column < n; ++column) {
        std::size_t pivot = column;
        for (std::size_t row = column + 1; row < n; ++row)
            if (std::fabs(a[row * n + column]) > std::fabs(a[pivot * n + column])) pivot = row;
        for (std::size_t k = 0; k < n; ++k) {
            std::swap(a[column * n + k], a[pivot * n + k]);
            std::swap(inverse[column * n + k], inverse[pivot * n + k]);
        }

        const double scale = 1 / a[column * n + column];
        for (std::size_t k = 0; k < n; ++k) {
            a[column * n + k] *= scale;
            inverse[column * n + k] *= scale;
        }
        for (std::size_t row = 0; row < n; ++row) {
            const double factor = a[row * n + column];
            if (row == column || factor == 0) continue;

            for (std::size_t k = 0; k < n; ++k) {
                a[row * n + k] -= factor * a[column * n + k];
                inverse[row * n + k] -= factor * inverse[column * n + k];
            }
        }
    }
    return inverse;
}

} // namespace

// The wanted motion: how much of each target a driver direction shows. All of one at its own direction, changing
// evenly in between; targets sharing a direction are averaged. The shares add up to 1.
struct TriggerFitter::Mixer {
    explicit Mixer(std::vector<Vec> directions) : targets(std::move(directions)) {
        const std::size_t n = targets.size(), size = n + 1;
        std::vector<double> system(size * size, 1.0);
        for (std::size_t a = 0; a < n; ++a)
            for (std::size_t b = 0; b < n; ++b)
                system[a * size + b] = a == b ? -1e-4 : AngleBetween(targets[a], targets[b]);
        system[n * size + n] = 0;
        inverse = Inverted(std::move(system), size);
    }

    std::vector<double> Shares(const Vec& direction) const {
        const std::size_t n = targets.size(), size = n + 1;
        std::vector<double> shares(n);
        for (std::size_t i = 0; i < n; ++i) {
            shares[i] = inverse[n * size + i];
            for (std::size_t j = 0; j < n; ++j)
                shares[i] += AngleBetween(direction, targets[j]) * inverse[j * size + i];
        }
        return shares;
    }

    std::vector<Vec> targets;
    std::vector<double> inverse;
};

TriggerFitter::Layout TriggerFitter::MakeLayout(std::vector<Quat> targets, const Quat& bind, const Vec& axis,
                                                double twistRange) {
    Layout layout;
    layout.targets = std::move(targets);

    std::vector<Vec> directions;
    for (const Quat& target : layout.targets) directions.push_back(Rotate(target, axis));

    // Twist is measured from the shortest turn out of a reference rotation: the bind pose, or the target nearest to
    // the others when one of them points almost opposite to it.
    const auto farthest = [&](const Quat& rotation) {
        double angle = 0;
        for (const Vec& direction : directions) angle = std::max(angle, AngleBetween(Rotate(rotation, axis), direction));
        return angle;
    };
    Quat reference = bind;
    if (farthest(bind) > kFarthestTurn)
        for (const Quat& target : layout.targets)
            if (farthest(target) < farthest(reference)) reference = target;

    const Vec referenceDirection = Rotate(reference, axis);
    const auto untwisted = [&](const Vec& direction) {
        return Multiply(ShortestTurn<Quat>(referenceDirection, direction), reference);
    };
    std::vector<double> twists;
    for (std::size_t i = 0; i < directions.size(); ++i) {
        const Quat rest = Multiply(Conjugate(untwisted(directions[i])), layout.targets[i]);
        twists.push_back(Dot3(ToTurn<Vec>(rest), axis));
    }

    // Every direction is sampled over the twist range, around the twist the targets have there.
    const Mixer mixer(directions);
    const int steps = twistRange > 0 ? int(std::ceil(twistRange / kTwistStep)) : 0;
    const auto addDirection = [&](const Vec& direction, const Quat* target) {
        const auto shares = mixer.Shares(direction);
        double center = 0;
        for (std::size_t i = 0; i < twists.size(); ++i) center += shares[i] * twists[i];

        const Quat base = untwisted(direction);
        for (int step = -steps; step <= steps; ++step) {
            const double twist = center + (steps ? twistRange * step / steps : 0.0);
            Sample sample;
            sample.rotation = Multiply(base, FromTurn<Quat>(Scaled(axis, twist)));
            sample.shares = shares;
            if (target && step == 0) {
                sample.rotation = *target;
                sample.weight = kTargetWeight;
            }
            layout.samples.push_back(std::move(sample));
        }
    };
    for (std::size_t i = 0; i < directions.size(); ++i) addDirection(directions[i], &layout.targets[i]);

    // An even spiral over the sphere.
    const Range<Vec> range(directions);
    for (int i = 0; i < kDirections; ++i) {
        const double z = 1 - 2 * (i + 0.5) / kDirections;
        const double around = (i + 0.5) * kPi * (3 - std::sqrt(5.0));
        const double radius = std::sqrt(1 - z * z);
        const Vec direction{radius * std::cos(around), radius * std::sin(around), z};
        if (range.Holds(direction)) addDirection(direction, nullptr);
    }

    PlaceTriggers(layout);
    for (const Quat& trigger : layout.triggers) layout.triggerShares.push_back(mixer.Shares(Rotate(trigger, axis)));
    return layout;
}

// The targets keep a trigger each. The rest go one by one to the sample farthest from every trigger, then move to
// the middle of the samples nearest to them.
void TriggerFitter::PlaceTriggers(Layout& layout) {
    const auto& samples = layout.samples;
    auto& triggers = layout.triggers;
    const std::size_t limit = std::size_t(limits::kMaxProceduralTriggers);

    std::vector<double> nearest(samples.size(), DBL_MAX);
    const auto add = [&](const Quat& rotation) {
        triggers.push_back(rotation);
        for (std::size_t i = 0; i < samples.size(); ++i)
            nearest[i] = std::min(nearest[i], TurnBetween(samples[i].rotation, rotation));
    };
    for (const Quat& target : layout.targets) {
        const bool placed = std::any_of(triggers.begin(), triggers.end(), [&](const Quat& trigger) {
            return TurnBetween(trigger, target) < kSamePlace;
        });
        if (!placed && triggers.size() < limit) add(target);
    }

    const std::size_t fixed = triggers.size();
    while (triggers.size() < limit) {
        const auto farthest = std::max_element(nearest.begin(), nearest.end());
        if (*farthest < kSamePlace) break;
        add(samples[std::size_t(farthest - nearest.begin())].rotation);
    }

    for (int pass = 0; pass < kSpreadPasses; ++pass) {
        std::vector<Quat> sums(triggers.size(), Quat{0, 0, 0, 0});
        for (const Sample& sample : samples) {
            std::size_t owner = 0;
            double closest = 0;
            for (std::size_t t = 0; t < triggers.size(); ++t) {
                const double dot = Dot4(sample.rotation, triggers[t]);
                if (std::fabs(dot) <= std::fabs(closest)) continue;
                closest = dot;
                owner = t;
            }

            const double sign = closest < 0 ? -1 : 1;
            sums[owner].w += sample.rotation.w * sign;
            sums[owner].x += sample.rotation.x * sign;
            sums[owner].y += sample.rotation.y * sign;
            sums[owner].z += sample.rotation.z * sign;
        }
        for (std::size_t t = fixed; t < triggers.size(); ++t)
            if (Dot4(sums[t], sums[t]) > 0) triggers[t] = Normalized(sums[t]);
    }

    layout.distances.resize(samples.size() * triggers.size());
    for (std::size_t i = 0; i < samples.size(); ++i) {
        double* row = &layout.distances[i * triggers.size()];
        for (std::size_t t = 0; t < triggers.size(); ++t) row[t] = TurnBetween(samples[i].rotation, triggers[t]);
        layout.reach = std::max(layout.reach, *std::min_element(row, row + triggers.size()));
    }
    layout.reach = std::max(layout.reach, kSmallestReach);
}

// Fits the poses and tolerances of the generated triggers to the poses wanted at the samples.
class TriggerFitter::Solver {
public:
    struct Result {
        std::vector<Pose> poses;
        std::vector<double> tolerances;
        double miss = DBL_MAX;
    };

    // `goals` are the wanted poses at the samples and `rests` at the triggers. `spread` is the size of the helper's
    // movement, which puts positions on one scale with rotations.
    Solver(const Layout& layout, std::vector<Pose> goals, std::vector<Pose> rests, double spread)
        : layout_(layout), goals_(std::move(goals)), rests_(std::move(rests)), count_(layout.triggers.size()),
          positionScale_(spread > 1e-4 ? 1 / (spread * spread) : 0) {}

    // The best tolerance shared by every trigger.
    Result Shared() {
        Result best;
        for (const double factor : kReaches) KeepBetter(best, std::vector<double>(count_, layout_.reach * factor));
        return best;
    }

    // Gives each trigger its own tolerance. None gets narrower than the shared one, so the entry covers at least the
    // driver rotations it covers with that. Each step follows the sign of its slope, growing while the sign holds.
    Result Balanced(Result best) {
        const double narrowest = best.tolerances.front();
        std::vector<double> tolerances(count_, std::min(narrowest * kWiderStart, kPi));
        std::vector<double> steps(count_, kFirstStep), before(count_, 0.0);

        for (int round = 0; round < kBalanceRounds; ++round) {
            KeepBetter(best, tolerances);

            for (std::size_t t = 0; t < count_; ++t) {
                const double turn = slopes_[t] * before[t];
                if (turn > 0) steps[t] = std::min(steps[t] * 1.2, kWidestStep);
                if (turn < 0) steps[t] *= 0.5;
                before[t] = turn < 0 ? 0 : slopes_[t];
                if (before[t] == 0) continue;

                const double change = std::exp(before[t] > 0 ? -steps[t] : steps[t]);
                tolerances[t] = std::clamp(tolerances[t] * change, narrowest, kPi);
            }
        }
        return best;
    }

private:
    // A trigger in reach of a sample, with its engine weight.
    struct Active {
        std::size_t trigger;
        double weight;
    };

    void KeepBetter(Result& best, const std::vector<double>& tolerances) {
        Weigh(tolerances);
        auto poses = FitPoses();
        const double miss = Score(poses, tolerances);
        if (!best.poses.empty() && miss >= best.miss) return;
        best = {std::move(poses), tolerances, miss};
    }

    void Weigh(const std::vector<double>& tolerances) {
        const std::size_t samples = layout_.samples.size();
        active_.clear();
        ends_.resize(samples);
        totals_.resize(samples);

        for (std::size_t i = 0; i < samples; ++i) {
            const double* distances = &layout_.distances[i * count_];
            const std::size_t begin = active_.size();
            double total = 0;
            for (std::size_t t = 0; t < count_; ++t) {
                const double weight = 1 - distances[t] / tolerances[t];
                if (weight <= 0) continue;
                active_.push_back({t, weight});
                total += weight;
            }
            for (std::size_t k = begin; k < active_.size(); ++k) active_[k].weight /= total;

            ends_[i] = active_.size();
            totals_[i] = total;
        }
    }

    // The engine never normalizes its blend, and a rotation shorter than 1 squashes the bone. The fitted rotations keep
    // the lengths the fit gives them, slightly off 1, so the blend comes out at 1.
    std::vector<Pose> FitPoses() const {
        const double stiffness = kStiffness * kStiffness * double(layout_.samples.size());
        std::vector<double> system(count_ * count_, 0.0);
        std::vector<Pose> poses(count_);
        for (std::size_t t = 0; t < count_; ++t) {
            system[t * count_ + t] = stiffness;
            for (std::size_t c = 0; c < poses[t].size(); ++c) poses[t][c] = rests_[t][c] * stiffness;
        }

        // Only the half of the system below its diagonal is read.
        std::size_t begin = 0;
        for (std::size_t i = 0; i < goals_.size(); ++i) {
            for (std::size_t r = begin; r < ends_[i]; ++r) {
                const std::size_t row = active_[r].trigger;
                const double scaled = active_[r].weight * layout_.samples[i].weight;
                for (std::size_t k = begin; k <= r; ++k)
                    system[row * count_ + active_[k].trigger] += scaled * active_[k].weight;
                for (std::size_t c = 0; c < goals_[i].size(); ++c) poses[row][c] += scaled * goals_[i][c];
            }
            begin = ends_[i];
        }
        SolveSymmetric(system, poses);
        return poses;
    }

    static double RotationDot(const Pose& a, const Pose& b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    }

    static void FlipRotation(Pose& pose) {
        for (std::size_t c = 0; c < 4; ++c) pose[c] = -pose[c];
    }

    // How far the engine's own blend of the fitted triggers stays from the wanted poses. Also finds how that changes
    // with the logarithm of each tolerance.
    double Score(const std::vector<Pose>& poses, const std::vector<double>& tolerances) {
        slopes_.assign(count_, 0.0);
        double sum = 0;
        std::size_t begin = 0;
        for (std::size_t i = 0; i < goals_.size(); ++i) {
            Pose blend{};
            for (std::size_t k = begin; k < ends_[i]; ++k) {
                const Pose& pose = poses[active_[k].trigger];
                if (RotationDot(blend, pose) < 0) FlipRotation(blend);
                for (std::size_t c = 0; c < pose.size(); ++c) blend[c] += pose[c] * active_[k].weight;
            }
            if (RotationDot(blend, goals_[i]) < 0) FlipRotation(blend);

            Pose off;
            double miss = 0;
            for (std::size_t c = 0; c < off.size(); ++c) {
                const double apart = blend[c] - goals_[i][c];
                off[c] = c < 4 ? apart : apart * positionScale_;
                miss += apart * off[c];
            }
            sum += miss * layout_.samples[i].weight;

            const double* distances = &layout_.distances[i * count_];
            for (std::size_t k = begin; k < ends_[i]; ++k) {
                const std::size_t t = active_[k].trigger;
                Pose pose = poses[t];
                if (RotationDot(blend, pose) < 0) FlipRotation(pose);

                double toward = 0;
                for (std::size_t c = 0; c < off.size(); ++c) toward += off[c] * (pose[c] - blend[c]);
                slopes_[t] += layout_.samples[i].weight * toward * distances[t] / (tolerances[t] * totals_[i]);
            }
            begin = ends_[i];
        }
        return sum;
    }

    const Layout& layout_;
    std::vector<Pose> goals_, rests_;
    std::size_t count_;
    double positionScale_;

    // Per sample: where its entries in `active_` end, and the sum of their weights before they are scaled to 1.
    std::vector<Active> active_;
    std::vector<std::size_t> ends_;
    std::vector<double> totals_;
    std::vector<double> slopes_;
};

std::vector<std::pair<int, int>> TriggerFitter::Fit(ProceduralBone& pb, const Quaternion& driverBind,
                                                    const Vector3& twistAxis) {
    if (pb.triggers.empty()) return {};

    const auto wide = [](const Quaternion& q) { return Normalized(Quat{q.w, q.x, q.y, q.z}); };
    std::vector<Quat> targets;
    for (const ProceduralBoneTrigger& trigger : pb.triggers) targets.push_back(wide(trigger.trigger));

    const Quat bind = wide(driverBind);
    const Vec axis{twistAxis.x, twistAxis.y, twistAxis.z};
    const double twistRange = std::clamp(double(pb.twistRange), 0.0, kPi);
    const Layout layout = MakeLayout(std::move(targets), bind, axis, twistRange);

    // The helper's rotation, as a turn from its first target, and its position are mixed by the same shares.
    const Quat first = wide(pb.triggers.front().quat);
    std::vector<Vec> turns;
    double spread = 0;
    for (const ProceduralBoneTrigger& trigger : pb.triggers) {
        const Vector3 &p = trigger.pos, &origin = pb.triggers.front().pos;
        turns.push_back(ToTurn<Vec>(Multiply(Conjugate(first), wide(trigger.quat))));
        spread = std::max(spread, Length(Vec{p.x - origin.x, p.y - origin.y, p.z - origin.z}));
    }

    std::vector<std::pair<int, int>> averaged;
    for (std::size_t a = 0; a < turns.size(); ++a) {
        const ProceduralBoneTrigger& one = pb.triggers[a];
        const Vec direction = Rotate(layout.targets[a], axis);
        for (std::size_t b = a + 1; b < turns.size(); ++b) {
            const ProceduralBoneTrigger& other = pb.triggers[b];
            if (AngleBetween(direction, Rotate(layout.targets[b], axis)) > kSameTarget) continue;

            const Vec shift{one.pos.x - other.pos.x, one.pos.y - other.pos.y, one.pos.z - other.pos.z};
            if (TurnBetween(wide(one.quat), wide(other.quat)) > kSameTarget || Length(shift) > kSamePosition)
                averaged.emplace_back(one.number, other.number);
        }
    }

    const auto wanted = [&](const std::vector<double>& shares) {
        Vec turn, position;
        for (std::size_t i = 0; i < shares.size(); ++i) {
            const Vector3& p = pb.triggers[i].pos;
            turn = {turn.x + turns[i].x * shares[i], turn.y + turns[i].y * shares[i], turn.z + turns[i].z * shares[i]};
            position = {position.x + p.x * shares[i], position.y + p.y * shares[i], position.z + p.z * shares[i]};
        }
        const Quat q = Multiply(first, FromTurn<Quat>(turn));
        return Pose{q.w, q.x, q.y, q.z, position.x, position.y, position.z};
    };

    std::vector<Pose> goals, rests;
    for (const Sample& sample : layout.samples) goals.push_back(wanted(sample.shares));
    for (const auto& shares : layout.triggerShares) rests.push_back(wanted(shares));

    Solver solver(layout, std::move(goals), std::move(rests), spread);
    const Solver::Result best = solver.Balanced(solver.Shared());

    std::vector<ProceduralBoneTrigger> fitted;
    for (std::size_t t = 0; t < layout.triggers.size(); ++t) {
        const Quat& driver = layout.triggers[t];
        const Pose& pose = best.poses[t];
        ProceduralBoneTrigger trigger;
        trigger.tolerance = float(best.tolerances[t]);
        trigger.trigger = {float(driver.x), float(driver.y), float(driver.z), float(driver.w)};
        trigger.quat = {float(pose[1]), float(pose[2]), float(pose[3]), float(pose[0])};
        trigger.pos = {float(pose[4]), float(pose[5]), float(pose[6])};
        trigger.absolutePose = true;
        fitted.push_back(trigger);
    }
    pb.triggers = std::move(fitted);
    return averaged;
}

} // namespace pulse::compile
