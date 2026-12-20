#include "project_a.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace project_a {
namespace {
void addError(AxisMetrics& m, double value, double& sum_sq, std::size_t& count) {
    m.max_abs = std::max(m.max_abs, std::abs(value));
    sum_sq += value * value;
    ++count;
}
void finishRms(AxisMetrics& m, double sum_sq, std::size_t count) {
    m.rms = count == 0 ? 0.0 : std::sqrt(sum_sq / static_cast<double>(count));
}
}

Verification verifyGcode(const Config& cfg, const Trajectory& tr,
                         const std::string& gcode_text, const ParsedProgram& parsed) {
    if (tr.samples.size()<2) throw std::runtime_error("verification requires at least two reference samples");
    Verification v;
    v.forbidden_markers_absent = gcode_text.find("OFFLINE_TEST_BEGIN") == std::string::npos &&
                                 gcode_text.find("OFFLINE_TEST_END") == std::string::npos;
    v.axes_complete = (cfg.fullDiameter() ? (parsed.numbered_r02 && parsed.saw_g56 && std::abs(parsed.datum_x-tr.samples.front().x)<=1.1e-9 && std::abs(parsed.datum_z-tr.samples.front().z)<=1.1e-9) : !parsed.numbered_r02) && parsed.samples.size() == tr.samples.size() && parsed.segments.size() + 1 == parsed.samples.size();
    v.time_reconstruction = v.axes_complete;
    v.spindle_independence = true;
    v.c_constant_speed = true;
    v.velocity_limits = true;
    v.acceleration_limits = true;
    v.quantization_ok = true;

    double sx = 0.0, sz = 0.0, sb = 0.0, sc = 0.0;
    std::size_t nx = 0, nz = 0, nb = 0, nc = 0;
    double smx = 0.0, smz = 0.0, smb = 0.0, smc = 0.0;
    std::size_t nmx = 0, nmz = 0, nmb = 0, nmc = 0;
    const std::size_t node_count = std::min(parsed.samples.size(), tr.samples.size());
    for (std::size_t i = 0; i < node_count; ++i) {
        const auto& a = parsed.samples[i];
        const auto& b = tr.samples[i];
        addError(v.x_position_error, a.x - b.x, sx, nx);
        addError(v.z_position_error, a.z - b.z, sz, nz);
        addError(v.b_position_error, a.b_deg - b.b_deg, sb, nb);
        addError(v.c_position_error, a.c_deg - b.c_deg, sc, nc);
        const double terr = std::abs(a.time_s - b.time_s);
        v.max_time_error_s = std::max(v.max_time_error_s, terr);
        if (terr > 1e-8) v.time_reconstruction = false;
    }
    finishRms(v.x_position_error, sx, nx);
    finishRms(v.z_position_error, sz, nz);
    finishRms(v.b_position_error, sb, nb);
    finishRms(v.c_position_error, sc, nc);

    std::vector<double> vx, vz, vb, vc, dts;
    vx.reserve(parsed.segments.size()); vz.reserve(parsed.segments.size());
    vb.reserve(parsed.segments.size()); vc.reserve(parsed.segments.size()); dts.reserve(parsed.segments.size());
    for (const auto& seg : parsed.segments) {
        const double dt = seg.duration_s;
        const double xvel = (seg.x1 - seg.x0) / dt;
        const double zvel = (seg.z1 - seg.z0) / dt;
        const double bvel = (seg.b1_deg - seg.b0_deg) / dt;
        const double cvel = (seg.c1_deg - seg.c0_deg) / dt;
        vx.push_back(xvel); vz.push_back(zvel); vb.push_back(bvel); vc.push_back(cvel); dts.push_back(dt);
        v.max_x_velocity = std::max(v.max_x_velocity, std::abs(xvel));
        v.max_z_velocity = std::max(v.max_z_velocity, std::abs(zvel));
        v.max_b_velocity_deg_s = std::max(v.max_b_velocity_deg_s, std::abs(bvel));
        v.max_c_velocity_deg_s = std::max(v.max_c_velocity_deg_s, std::abs(cvel));
        const double workpiece_rpm = cvel / 6.0;
        v.max_workpiece_rpm_error = std::max(v.max_workpiece_rpm_error, std::abs(workpiece_rpm - cfg.workpiece_rpm));
        v.max_tool_rpm_error = std::max(v.max_tool_rpm_error, std::abs(seg.tool_rpm - cfg.tool_rpm));
        if (std::abs(workpiece_rpm - cfg.workpiece_rpm) > 1e-6) v.c_constant_speed = false;
        if (std::abs(seg.tool_rpm - cfg.tool_rpm) > 1e-9) v.spindle_independence = false;
        if (std::abs(xvel) > cfg.x_max_velocity + 1e-5 || std::abs(zvel) > cfg.z_max_velocity + 1e-5 ||
            std::abs(bvel) > cfg.b_max_velocity + 1e-5 || std::abs(cvel - cfg.c_speed_deg_s) > 1e-5) {
            v.velocity_limits = false;
        }
        if (std::abs(dt - 60.0 / seg.feed_inverse_min) > 1e-12) v.time_reconstruction = false;
    }
    for (std::size_t i = 1; i < vx.size(); ++i) {
        const double dt = 0.5 * (dts[i] + dts[i - 1]);
        const double ax = (vx[i] - vx[i - 1]) / dt;
        const double az = (vz[i] - vz[i - 1]) / dt;
        const double ab = (vb[i] - vb[i - 1]) / dt;
        const double ac = (vc[i] - vc[i - 1]) / dt;
        v.max_x_acceleration = std::max(v.max_x_acceleration, std::abs(ax));
        v.max_z_acceleration = std::max(v.max_z_acceleration, std::abs(az));
        v.max_b_acceleration_deg_s2 = std::max(v.max_b_acceleration_deg_s2, std::abs(ab));
        v.max_c_acceleration_deg_s2 = std::max(v.max_c_acceleration_deg_s2, std::abs(ac));
        if (std::abs(ax) > cfg.x_max_acceleration + 1e-3 || std::abs(az) > cfg.z_max_acceleration + 1e-3 ||
            std::abs(ab) > cfg.b_max_acceleration + 1e-3 || std::abs(ac) > 1e-3) {
            v.acceleration_limits = false;
        }
    }

    for (std::size_t i = 0; i < parsed.segments.size(); ++i) {
        const auto& seg = parsed.segments[i];
        const double mid_t = seg.start_time_s + 0.5 * seg.duration_s;
        const auto ref = evaluateTrajectoryAtTime(cfg, tr, mid_t);
        const double mid_x = 0.5 * (seg.x0 + seg.x1);
        const double mid_z = 0.5 * (seg.z0 + seg.z1);
        const double mid_b = 0.5 * (seg.b0_deg + seg.b1_deg);
        const double mid_c = 0.5 * (seg.c0_deg + seg.c1_deg);
        addError(v.midpoint_x_chord_error, mid_x - ref.x, smx, nmx);
        addError(v.midpoint_z_chord_error, mid_z - ref.z, smz, nmz);
        addError(v.midpoint_b_chord_error, mid_b - ref.b_deg, smb, nmb);
        addError(v.midpoint_c_chord_error, mid_c - ref.c_deg, smc, nmc);
    }
    finishRms(v.midpoint_x_chord_error, smx, nmx);
    finishRms(v.midpoint_z_chord_error, smz, nmz);
    finishRms(v.midpoint_b_chord_error, smb, nmb);
    finishRms(v.midpoint_c_chord_error, smc, nmc);

    const double max_position_error = std::max({v.x_position_error.max_abs, v.z_position_error.max_abs,
                                                 v.b_position_error.max_abs, v.c_position_error.max_abs});
    if (max_position_error > 1.1e-9) v.quantization_ok = false;
    v.pass = v.axes_complete && v.time_reconstruction && v.spindle_independence && v.c_constant_speed &&
             v.velocity_limits && v.acceleration_limits && v.quantization_ok && v.forbidden_markers_absent;
    v.detail = v.pass ? "Offline dialect parse/round-trip and virtual constraints passed; no physical machine claim." :
                        "One or more offline round-trip or virtual constraint checks failed.";
    return v;
}

} // namespace project_a
