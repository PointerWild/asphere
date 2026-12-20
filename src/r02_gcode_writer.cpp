#include "project_a.hpp"
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace project_a {
std::string generateR02Gcode(const Config& cfg, const Trajectory& tr, bool assumed_mm) {
    if(cfg.parametric_b_sim) throw std::runtime_error("hypothetical model requires separate XZB candidate dialect");
    if (!assumed_mm || !cfg.fullDiameter() || cfg.coordinate_decimals != kR02CoordinateDecimals || tr.samples.size()<3 || tr.samples.size()>cfg.max_trajectory_segments+1 || tr.samples.size()>kMaxTrajectorySegments+1)
        throw std::runtime_error("R02 requires explicit mm assumption, full diameter, 9 decimals and bounded samples");
    const double r=pathRadius(cfg);
    const auto& first=tr.samples.front();
    if (first.x != -r || tr.samples.back().x != r || first.time_s!=0.0 || first.c_deg!=0.0 || !std::isfinite(first.z) || !std::isfinite(first.b_deg))
        throw std::runtime_error("R02 invalid initial/final virtual pose");
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::fixed << std::setprecision(cfg.coordinate_decimals);
    // Private offline dialect: prepositioned virtual state, not a physical positioning instruction.
    out << "N" << kR02FirstLine << " G90\nN" << kR02DatumLine << " G56 X" << first.x << " Z" << first.z << '\n';
    std::uint64_t n=2*kR02LineStep;
    auto prefix=[&](){out << 'N' << n << ' '; n+=kR02LineStep;};
    auto line=[&](const char* s){prefix(); out << s << '\n';};
    line("G21"); line("G93");
    line("( FORMAT: CUSTOMER_SIM_GCODE_R02 )");
    line("( STATUS: SIMULATION_ONLY )");
    line("( AXIS_MAP: VIRTUAL_ONLY )");
    line("( LENGTH_UNIT: MM_ASSUMPTION_FOR_SIMULATION_ONLY )");
    line("( TOOL_COMPENSATION: NOT_APPLIED )");
    line("( GM5_NATIVE: NOT_VERIFIED )");
    line("( PRODUCTION_APPROVED = FALSE )");
    line("( ALLOW_MACHINE_EXPORT = FALSE )");
    line("( SCOPE: CONDITIONAL_ASP_ONLY; FULL_POLISH_PROFILE_BLOCKED )");
    line("( INITIAL_STATE: VIRTUAL_PREPOSITIONED; G56_XZ_ONLY; G0_INITIAL_RECORD_NO_TRAVEL )");
    line("( JERK_LIMIT: NOT_SUPPLIED; TRAPEZOIDAL_ACCELERATION_PROFILE )");
    prefix(); out << "G0 X" << first.x << " Z" << first.z << " B" << first.b_deg << " C" << first.c_deg << '\n';
    prefix(); out << "M3 S" << std::setprecision(9) << cfg.tool_rpm << '\n';
    for (std::size_t i=1;i<tr.samples.size();++i) {
        const auto& s=tr.samples[i]; const auto& prev=tr.samples[i-1];
        const double dt=s.time_s-prev.time_s;
        if (!(dt>0) || !std::isfinite(dt) || !std::isfinite(60.0/dt) || !(s.x>prev.x) ||
            !std::isfinite(s.x) || !std::isfinite(s.z) || !std::isfinite(s.b_deg) || !std::isfinite(s.c_deg))
            throw std::runtime_error("R02 invalid sample");
        prefix(); out << std::setprecision(cfg.coordinate_decimals) << "G1 X" << s.x << " Z" << s.z << " B" << s.b_deg << " C" << s.c_deg
                      << " F" << std::setprecision(cfg.feed_decimals) << 60.0/dt << '\n';
    }
    line("M5"); line("M30");
    return out.str();
}
}
