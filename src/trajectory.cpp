#include "project_a.hpp"
#include "coordinate_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace project_a {

double pathRadius(const Config& cfg) {
    if (!cfg.fullDiameter()) return cfg.conditional_asphere_end_radius;
    const double r = cfg.machining_diameter / 2.0;
    if (!std::isfinite(r) || !(r > 0) || r > cfg.conditional_asphere_end_radius || r > cfg.connection_radius_start_diameter / 2.0)
        throw std::runtime_error("BLOCKED: requested machining diameter exceeds conditional ASP geometry or is invalid; R01 transition/platform not verified");
    return r;
}
namespace {
struct PathDerivatives {
    double x1{1.0}, x2{0.0};
    double z1{}, z2{};
    double b1_deg{}, b2_deg{};
};

PathDerivatives derivativesAt(const Config& cfg, double r) {
    // hypotheticalBGeometry validates and evaluates this same signed meridian.
    if(cfg.parametric_b_sim) {const auto g=hypotheticalBGeometry(cfg,r);return {g.x1,g.x2,g.z1,g.z2,g.b1_deg,g.b2_deg};}
    const auto p = cfg.fullDiameter() ? evaluateSignedMeridian(cfg, r) : evaluateAsphere(cfg, r);
    PathDerivatives d;
    d.z1 = p.d1;
    d.z2 = p.d2;
    const double denom = 1.0 + p.d1 * p.d1;
    d.b1_deg = -p.d2 / denom * 180.0 / kPi;
    d.b2_deg = (-p.d3 / denom + 2.0 * p.d1 * p.d2 * p.d2 / (denom * denom)) * 180.0 / kPi;
    if(!std::isfinite(d.z1)||!std::isfinite(d.z2)||!std::isfinite(d.b1_deg)||!std::isfinite(d.b2_deg)) throw std::runtime_error("nonfinite path derivatives");
    return d;
}

struct ScalarLaw {
    double distance{};
    double vmax{};
    double accel{};
    double t_accel{};
    double t_cruise{};
    double duration{};
    double peak{};
    bool triangular{};

    void initialize(double d, double v, double a) {
        distance = d;
        vmax = v;
        accel = a;
        const double d_acc = 0.5 * vmax * vmax / accel;
        if (2.0 * d_acc >= distance) {
            triangular = true;
            peak = std::sqrt(distance * accel);
            t_accel = peak / accel;
            t_cruise = 0.0;
            duration = 2.0 * t_accel;
        } else {
            triangular = false;
            peak = vmax;
            t_accel = vmax / accel;
            const double cruise_distance = distance - 2.0 * d_acc;
            t_cruise = cruise_distance / vmax;
            duration = 2.0 * t_accel + t_cruise;
        }
    }

    void at(double t, double& r, double& v, double& a) const {
        const double eps = 1e-12;
        if (t <= 0.0) { r = 0.0; v = 0.0; a = accel; return; }
        if (t >= duration) { r = distance; v = 0.0; a = 0.0; return; }
        if (t < t_accel) {
            r = 0.5 * accel * t * t;
            v = accel * t;
            a = accel;
            return;
        }
        if (t < t_accel + t_cruise - eps) {
            const double tc = t - t_accel;
            r = 0.5 * accel * t_accel * t_accel + peak * tc;
            v = peak;
            a = 0.0;
            return;
        }
        const double td = duration - t;
        r = distance - 0.5 * accel * td * td;
        v = accel * td;
        a = -accel;
    }
};

std::size_t checkedIntervals(const Config& cfg, double duration) {
    const double interval_count = std::ceil(duration / cfg.sample_period_s);
    if (!std::isfinite(interval_count) || interval_count > static_cast<double>(kMaxTrajectorySegments) || interval_count < 2 || interval_count > static_cast<double>(cfg.max_trajectory_segments)) throw std::runtime_error("invalid trajectory sample count");
    std::size_t intervals = static_cast<std::size_t>(interval_count);
    if (cfg.fullDiameter() && intervals % 2 != 0) ++intervals;
    if(intervals>cfg.max_trajectory_segments || intervals>kMaxTrajectorySegments || (cfg.xzb_candidate && intervals>kMaxCandidateSegments) || kR02LineStep*(static_cast<std::uint64_t>(intervals)+18)>4294967295ULL) throw std::runtime_error("trajectory count exceeds protected limit after center adjustment");
    return intervals;
}

struct LimitsAtSpeed {
    bool feasible{true};
    double accel_limit{std::numeric_limits<double>::infinity()};
};

LimitsAtSpeed accelerationLimit(const Config& cfg, double radial_v,
                               const std::vector<PathDerivatives>& grid) {
    LimitsAtSpeed out;
    for (const auto& d : grid) {
        const double terms[3][2] = {
            {d.x1, d.x2}, {d.z1, d.z2}, {d.b1_deg, d.b2_deg}
        };
        const double amax[3] = {cfg.x_max_acceleration, cfg.z_max_acceleration, cfg.b_max_acceleration};
        for (int axis = 0; axis < 3; ++axis) {
            const double curvature_term = std::abs(terms[axis][1]) * radial_v * radial_v;
            const double remaining = amax[axis] - curvature_term;
            if (remaining < 0.0) {
                out.feasible = false;
                out.accel_limit = -1.0;
                return out;
            }
            const double slope = std::abs(terms[axis][0]);
            if (slope > 1e-14) out.accel_limit = std::min(out.accel_limit, remaining / slope);
        }
    }
    return out;
}

Sample makeSample(const Config& cfg, const ScalarLaw& law, double t) {
    double r = 0.0, rv = 0.0, ra = 0.0;
    law.at(t, r, rv, ra);
    if (cfg.fullDiameter()) {
        r -= pathRadius(cfg);
        if (t == law.duration / 2.0) r = 0.0;
    }
    const auto d = derivativesAt(cfg, r);
    Sample s = VirtualMachineCoordinateSystem{}.mapReferencePoint(cfg, r, t);
    s.radial_velocity = rv;
    s.radial_acceleration = ra;
    s.x_velocity = cfg.parametric_b_sim ? d.x1*rv : rv;
    s.z_velocity = d.z1 * rv;
    s.b_velocity_deg_s = d.b1_deg * rv;
    s.c_velocity_deg_s = cfg.c_speed_deg_s;
    s.x_acceleration = cfg.parametric_b_sim ? d.x2*rv*rv+d.x1*ra : ra;
    s.z_acceleration = d.z2 * rv * rv + d.z1 * ra;
    s.b_acceleration_deg_s2 = d.b2_deg * rv * rv + d.b1_deg * ra;
    s.c_acceleration_deg_s2 = 0.0;
    s.workpiece_rpm = cfg.workpiece_rpm;
    s.tool_rpm = cfg.tool_rpm;
    const double finite_values[]={s.time_s,s.r,s.radial_velocity,s.radial_acceleration,s.x,s.z,s.b_deg,s.c_deg,s.x_velocity,s.z_velocity,s.b_velocity_deg_s,s.c_velocity_deg_s,s.x_acceleration,s.z_acceleration,s.b_acceleration_deg_s2,s.c_acceleration_deg_s2};
    for(double value:finite_values) if(!std::isfinite(value)) throw std::runtime_error("nonfinite generated trajectory sample");
    return s;
}
}

Trajectory generateTrajectory(const Config& cfg, double radial_feed_mm_s) {
    validateConfig(cfg);
    if (!std::isfinite(radial_feed_mm_s) || radial_feed_mm_s <= 0.0) {
        throw std::runtime_error("virtual radial feed must be a positive finite value");
    }
    if (pathRadius(cfg) > mathematicalDomainRadius(cfg)) {
        throw std::runtime_error("conditional geometry endpoint exceeds conic mathematical domain");
    }
    const double end = pathRadius(cfg);
    double vmax = cfg.parametric_b_sim ? radial_feed_mm_s : std::min({radial_feed_mm_s, cfg.x_max_velocity});
    const std::size_t kCheckCount = cfg.constraint_check_count;
    // Owned by this invocation, in the exact velocity scan order. Only
    // geometry is invariant. Every trial recomputes all speed-dependent terms.
    std::vector<PathDerivatives> grid;
    grid.reserve(kCheckCount);
    for (std::size_t i = 0; i < kCheckCount; ++i) {
        const double r = cfg.parametric_b_sim ? (2*end*static_cast<double>(i)/static_cast<double>(kCheckCount-1)-end) : end * static_cast<double>(i) / static_cast<double>(kCheckCount - 1);
        const auto d = derivativesAt(cfg, r);
        grid.push_back(d);
        if (cfg.parametric_b_sim && std::abs(d.x1)>1e-14) vmax=std::min(vmax,cfg.x_max_velocity/std::abs(d.x1));
        if (std::abs(d.z1) > 1e-14) vmax = std::min(vmax, cfg.z_max_velocity / std::abs(d.z1));
        if (std::abs(d.b1_deg) > 1e-14) vmax = std::min(vmax, cfg.b_max_velocity / std::abs(d.b1_deg));
    }
    if (!(vmax > 0.0)) throw std::runtime_error("no feasible radial velocity under virtual axis velocity limits");

    int search_iterations=0;
    auto accel = accelerationLimit(cfg, vmax, grid);
    if (!accel.feasible || !(accel.accel_limit > 0.0)) {
        double lo = 0.0, hi = vmax;
        for (int i = 0; i < cfg.velocity_search_max_iterations; ++i) {
            ++search_iterations;
            const double mid = 0.5 * (lo + hi);
            const auto candidate = accelerationLimit(cfg, mid, grid);
            if (candidate.feasible && candidate.accel_limit > 1e-8) lo = mid;
            else hi = mid;
        }
        vmax = lo;
        accel = accelerationLimit(cfg, vmax, grid);
    }
    if (!(vmax > 1e-10) || !accel.feasible || !(accel.accel_limit > 1e-8)) {
        throw std::runtime_error("no feasible radial acceleration under virtual axis acceleration limits; search iterations="+std::to_string(search_iterations));
    }

    // Conservative acceleration-limited trapezoid. No jerk limit is invented.
    const double radial_accel = std::min(cfg.virtual_radial_acceleration_mm_s2, cfg.acceleration_safety_factor * accel.accel_limit);
    if (!(radial_accel > 1e-8)) throw std::runtime_error("derived radial acceleration is too small; search iterations="+std::to_string(search_iterations));
    ScalarLaw law;
    law.initialize(cfg.fullDiameter() ? 2.0 * end : end, vmax, radial_accel);

    const auto intervals=checkedIntervals(cfg, law.duration);
    const double dt = law.duration / static_cast<double>(intervals);

    Trajectory tr;
    tr.duration_s = law.duration;
    tr.radial_feed_limit_mm_s = vmax;
    tr.radial_acceleration_mm_s2 = radial_accel;
    tr.acceleration_time_s = law.t_accel;
    tr.cruise_time_s = law.t_cruise;
    tr.sample_period_s = dt;
    tr.constraint_points_per_scan=cfg.constraint_check_count;
    tr.velocity_search_iterations_executed=search_iterations;
    tr.samples.reserve(intervals + 1);
    for (std::size_t i = 0; i <= intervals; ++i) {
        const double t = (i == intervals) ? law.duration : (cfg.fullDiameter() && i == intervals / 2 ? law.duration / 2.0 : dt * static_cast<double>(i));
        tr.samples.push_back(makeSample(cfg, law, t));
    }

    for (const auto& s : tr.samples) {
        if (std::abs(s.x_velocity) > cfg.x_max_velocity + 1e-8 ||
            std::abs(s.z_velocity) > cfg.z_max_velocity + 1e-8 ||
            std::abs(s.b_velocity_deg_s) > cfg.b_max_velocity + 1e-8 ||
            std::abs(s.x_acceleration) > cfg.x_max_acceleration + 1e-7 ||
            std::abs(s.z_acceleration) > cfg.z_max_acceleration + 1e-7 ||
            std::abs(s.b_acceleration_deg_s2) > cfg.b_max_acceleration + 1e-7) {
            throw std::runtime_error("generated trajectory violates a virtual axis limit");
        }
    }
    return tr;
}

Sample evaluateTrajectoryAtTime(const Config& cfg, const Trajectory& tr, double time_s) {
    if (tr.samples.size() < 2 || time_s < 0.0 || time_s > tr.duration_s + 1e-10) {
        throw std::runtime_error("reference trajectory sample time out of range");
    }
    // Reconstruct the same trapezoidal scalar law from the recorded trajectory metadata.
    ScalarLaw law;
    law.initialize((cfg.fullDiameter() ? 2.0 : 1.0) * pathRadius(cfg), tr.radial_feed_limit_mm_s, tr.radial_acceleration_mm_s2);
    const double t = std::min(time_s, law.duration);
    return makeSample(cfg, law, t);
}

} // namespace project_a
