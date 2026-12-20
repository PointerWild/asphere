#include "simulation_engine.hpp"

#include <algorithm>
#include <cmath>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace project_a {

SimulationSummary runVirtualPlayback(const Config& cfg, const Trajectory& tr) {
    if (tr.samples.size() < 2) throw std::runtime_error("virtual playback requires at least two trajectory samples");
    SimulationSummary s;
    s.sample_count = tr.samples.size();
    s.duration_s = tr.duration_s;
    s.start_r = (cfg.parametric_b_sim?tr.samples.front().path_coordinate:tr.samples.front().x);
    s.end_r = (cfg.parametric_b_sim?tr.samples.back().path_coordinate:tr.samples.back().x); // signed virtual meridian in R02
    s.c_start_deg = tr.samples.front().c_deg;
    s.c_end_deg = tr.samples.back().c_deg;
    s.workpiece_rpm_min = tr.samples.front().workpiece_rpm;
    s.workpiece_rpm_max = tr.samples.front().workpiece_rpm;
    s.tool_rpm_min = tr.samples.front().tool_rpm;
    s.tool_rpm_max = tr.samples.front().tool_rpm;
    s.playback_pass = true;
    for (std::size_t i = 0; i < tr.samples.size(); ++i) {
        const auto& p = tr.samples[i];
        if (!std::isfinite(p.time_s) || !std::isfinite(p.x) || !std::isfinite(p.z) ||
            !std::isfinite(p.b_deg) || !std::isfinite(p.c_deg)) s.playback_pass = false;
        if (i > 0) {
            const auto& prev = tr.samples[i - 1];
            if (!(p.time_s > prev.time_s) || p.c_deg < prev.c_deg) s.playback_pass = false;
        }
        s.workpiece_rpm_min = std::min(s.workpiece_rpm_min, p.workpiece_rpm);
        s.workpiece_rpm_max = std::max(s.workpiece_rpm_max, p.workpiece_rpm);
        s.tool_rpm_min = std::min(s.tool_rpm_min, p.tool_rpm);
        s.tool_rpm_max = std::max(s.tool_rpm_max, p.tool_rpm);
    }
    if (std::abs(s.start_r + (cfg.fullDiameter() ? pathRadius(cfg) : 0.0)) > 1e-8 || std::abs(s.end_r - pathRadius(cfg)) > 1e-8 || std::abs(s.workpiece_rpm_min - s.workpiece_rpm_max) > 1e-10 ||
        std::abs(s.tool_rpm_min - s.tool_rpm_max) > 1e-10) s.playback_pass = false;
    if (cfg.fullDiameter()) {
        std::size_t centers=0;
        for (std::size_t i=0;i<tr.samples.size();++i) {
            const auto u=[&](std::size_t j){return cfg.parametric_b_sim?tr.samples[j].path_coordinate:tr.samples[j].x;};
            if (u(i)==0.0) { ++centers; if (!((cfg.parametric_b_sim?tr.samples[i].radial_velocity:tr.samples[i].x_velocity)>0)) s.playback_pass=false; }
            if (i && !(u(i)>u(i-1))) s.playback_pass=false;
        }
        if (centers!=1) s.playback_pass=false;
    }
    return s;
}

std::string simulationSummaryCsv(const SimulationSummary& s) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "playback_pass,sample_count,duration_s,start_r,end_r,c_start_deg,c_end_deg,"
           "workpiece_rpm_min,workpiece_rpm_max,tool_rpm_min,tool_rpm_max,collision_status,material_removal_status\n";
    out << (s.playback_pass ? "true" : "false") << ',' << s.sample_count << ',' << s.duration_s << ','
        << s.start_r << ',' << s.end_r << ',' << s.c_start_deg << ',' << s.c_end_deg << ','
        << s.workpiece_rpm_min << ',' << s.workpiece_rpm_max << ',' << s.tool_rpm_min << ',' << s.tool_rpm_max << ','
        << s.collision_status << ',' << s.material_removal_status << '\n';
    return out.str();
}

std::string simulationSummaryMarkdown(const SimulationSummary& s) {
    std::ostringstream out;
    out << "# Virtual Playback Summary\n\n";
    out << "- Playback: " << (s.playback_pass ? "PASS" : "FAIL") << "\n";
    out << "- Samples: " << s.sample_count << "\n- Duration: " << s.duration_s << " s\n";
    out << "- Signed virtual meridian range (legacy: radial): " << s.start_r << " to " << s.end_r << "\n";
    out << "- Unwrapped C range: " << s.c_start_deg << " to " << s.c_end_deg << " deg\n";
    out << "- Workpiece spindle: " << s.workpiece_rpm_min << " to " << s.workpiece_rpm_max << " rpm\n";
    out << "- Tool spindle: " << s.tool_rpm_min << " to " << s.tool_rpm_max << " rpm\n";
    out << "- Collision check: `" << s.collision_status << "`\n";
    out << "- Material removal: `" << s.material_removal_status << "`\n\n";
    out << "This playback checks virtual sample integrity and spindle/time consistency only. It is not a physical machine, collision, contact, or removal simulation.\n";
    return out.str();
}

} // namespace project_a
