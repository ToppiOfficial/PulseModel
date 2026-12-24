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
// Tolerances tried, as multiples of the layout's reach. Below 1 the samples would have gaps.
constexpr double kReaches[] = {1.35, 1.5, 1.7, 1.9, 2.2};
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
    layout.bind = bind;
    layout.axis = axis;
    layout.twistRange = twistRange;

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

std::vector<std::pair<int, int>> TriggerFitter::Fit(ProceduralBone& pb, const Quaternion& driverBind,
                                                    const Vector3& twistAxis) {
    if (pb.triggers.empty()) return {};

    const auto wide = [](const Quaternion& q) { return Normalized(Quat{q.w, q.x, q.y, q.z}); };
    std::vector<Quat> targets;
    for (const ProceduralBoneTrigger& trigger : pb.triggers) targets.push_back(wide(trigger.trigger));

    const Quat bind = wide(driverBind);
    const Vec axis{twistAxis.x, twistAxis.y, twistAxis.z};
    const double twistRange = std::clamp(double(pb.twistRange), 0.0, kPi);
    const auto sameRotation = [](const Quat& a, const Quat& b) {
        return a.w == b.w && a.x == b.x && a.y == b.y && a.z == b.z;
    };
    const bool reused = layout_.twistRange == twistRange && sameRotation(layout_.bind, bind) &&
                        layout_.axis.x == axis.x && layout_.axis.y == axis.y && layout_.axis.z == axis.z &&
                        std::equal(targets.begin(), targets.end(), layout_.targets.begin(), layout_.targets.end(),
                                   sameRotation);
    if (!reused) layout_ = MakeLayout(std::move(targets), bind, axis, twistRange);

    // The helper's rotation, as a turn from its first target, and its position are mixed by the same shares.
    // A pose is the rotation's four values, then the position's three.
    using Pose = std::array<double, 7>;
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
        const Vec direction = Rotate(layout_.targets[a], axis);
        for (std::size_t b = a + 1; b < turns.size(); ++b) {
            const ProceduralBoneTrigger& other = pb.triggers[b];
            if (AngleBetween(direction, Rotate(layout_.targets[b], axis)) > kSameTarget) continue;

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

    const auto& samples = layout_.samples;
    const std::size_t count = layout_.triggers.size();
    std::vector<Pose> goals, rests;
    for (const Sample& sample : samples) goals.push_back(wanted(sample.shares));
    for (const auto& shares : layout_.triggerShares) rests.push_back(wanted(shares));

    // The triggers in reach of a sample and their engine weights.
    std::vector<std::pair<std::size_t, double>> active;
    const auto weigh = [&](std::size_t sample, double tolerance) {
        active.clear();
        double total = 0;
        for (std::size_t t = 0; t < count; ++t) {
            const double weight = 1 - layout_.distances[sample * count + t] / tolerance;
            if (weight <= 0) continue;
            active.emplace_back(t, weight);
            total += weight;
        }
        for (auto& [trigger, weight] : active) weight /= total;
    };

    // The engine never normalizes its blend, and a rotation shorter than 1 squashes the bone. The fitted rotations keep
    // the lengths the fit gives them, slightly off 1, so the blend comes out at 1.
    const auto fit = [&](double tolerance) {
        const double stiffness = kStiffness * kStiffness * double(samples.size());
        std::vector<double> system(count * count, 0.0);
        std::vector<Pose> poses(count);
        for (std::size_t t = 0; t < count; ++t) {
            system[t * count + t] = stiffness;
            for (std::size_t c = 0; c < poses[t].size(); ++c) poses[t][c] = rests[t][c] * stiffness;
        }

        for (std::size_t i = 0; i < samples.size(); ++i) {
            weigh(i, tolerance);
            for (const auto& [row, rowWeight] : active) {
                const double scaled = rowWeight * samples[i].weight;
                for (const auto& [column, weight] : active) system[row * count + column] += scaled * weight;
                for (std::size_t c = 0; c < goals[i].size(); ++c) poses[row][c] += scaled * goals[i][c];
            }
        }
        SolveSymmetric(system, poses);
        return poses;
    };

    // How far the engine's own blend of the fitted triggers stays from the wanted poses.
    const auto error = [&](const std::vector<Pose>& poses, double tolerance) {
        double sum = 0;
        for (std::size_t i = 0; i < samples.size(); ++i) {
            weigh(i, tolerance);
            Pose blend{};
            for (const auto& [trigger, weight] : active) {
                const Pose& pose = poses[trigger];
                double dot = 0;
                for (std::size_t c = 0; c < 4; ++c) dot += blend[c] * pose[c];
                for (std::size_t c = 0; c < 4; ++c) blend[c] = (dot < 0 ? -blend[c] : blend[c]) + pose[c] * weight;
                for (std::size_t c = 4; c < 7; ++c) blend[c] += pose[c] * weight;
            }

            double dot = 0, rotation = 0, position = 0;
            for (std::size_t c = 0; c < 4; ++c) dot += blend[c] * goals[i][c];
            for (std::size_t c = 0; c < 4; ++c) {
                const double miss = (dot < 0 ? -blend[c] : blend[c]) - goals[i][c];
                rotation += miss * miss;
            }
            for (std::size_t c = 4; c < 7; ++c) position += (blend[c] - goals[i][c]) * (blend[c] - goals[i][c]);
            if (spread > 1e-4) rotation += position / (spread * spread);
            sum += rotation * samples[i].weight;
        }
        return sum;
    };

    std::vector<Pose> best;
    double bestError = DBL_MAX, bestTolerance = 0;
    for (const double factor : kReaches) {
        const double tolerance = layout_.reach * factor;
        auto poses = fit(tolerance);
        const double miss = error(poses, tolerance);
        if (!best.empty() && miss >= bestError) continue;
        best = std::move(poses);
        bestError = miss;
        bestTolerance = tolerance;
    }

    std::vector<ProceduralBoneTrigger> fitted;
    for (std::size_t t = 0; t < count; ++t) {
        const Quat& driver = layout_.triggers[t];
        const Pose& pose = best[t];
        ProceduralBoneTrigger trigger;
        trigger.tolerance = float(bestTolerance);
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
