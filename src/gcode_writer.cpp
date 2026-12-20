#include "project_a.hpp"

#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace project_a {

std::string generateGcode(const Config& cfg, const Trajectory& tr, bool assumed_mm) {
    if (cfg.fullDiameter()) throw std::runtime_error("full diameter requires R02 offline dialect");
    if (!assumed_mm) throw std::runtime_error("CN generation requires explicit --assume-mm-for-simulation");
    if (tr.samples.size() < 2) throw std::runtime_error("trajectory contains insufficient samples");
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "( FORMAT: CUSTOMER_SIM_GCODE_V1 )\n";
    out << "( STATUS: SIMULATION_ONLY )\n";
    out << "( AXIS_MAP: VIRTUAL_ONLY )\n";
    out << "( LENGTH_UNIT: MM_ASSUMPTION_FOR_SIMULATION_ONLY )\n";
    out << "( TOOL_COMPENSATION: NOT_APPLIED )\n";
    out << "( GM5_NATIVE: NOT_VERIFIED )\n";
    out << "( PRODUCTION_APPROVED = FALSE )\n";
    out << "( ALLOW_MACHINE_EXPORT = FALSE )\n";
    out << "( WORKPIECE_SPINDLE_RPM: " << cfg.workpiece_rpm << " VIA UNWRAPPED C AXIS )\n";
    out << "( TOOL_SPINDLE_RPM: " << cfg.tool_rpm << " VIA SIMULATION M3 S )\n";
    out << "( RADIAL_FEED_MM_S_ASSUMPTION: " << std::setprecision(12) << tr.radial_feed_limit_mm_s << " )\n";
    out << "( RADIAL_ACCEL_MM_S2_DEMONSTRATION_ASSUMPTION: " << tr.radial_acceleration_mm_s2 << " )\n";
    out << "( RADIAL_SPIRAL_PITCH_MM_PER_REV_DEMONSTRATION: " << (tr.radial_feed_limit_mm_s / (cfg.workpiece_rpm / 60.0)) << " )\n";
    out << "( JERK_LIMIT: NOT_SUPPLIED; TRAPEZOIDAL_ACCELERATION_PROFILE )\n";
    out << "G21\nG90\nG93\n";
    out << std::fixed << std::setprecision(cfg.coordinate_decimals);
    const auto& first = tr.samples.front();
    out << "G0 X" << first.x << " Z" << first.z << " B" << first.b_deg << " C" << first.c_deg << "\n";
    out << "M3 S" << std::setprecision(0) << cfg.tool_rpm << "\n";
    out << std::setprecision(cfg.coordinate_decimals);
    for (std::size_t i = 1; i < tr.samples.size(); ++i) {
        const auto& s = tr.samples[i];
        const double dt = s.time_s - tr.samples[i - 1].time_s;
        if (!(dt > 0.0)) throw std::runtime_error("non-positive segment duration");
        const double inverse_time = 60.0 / dt;
        out << "G1 X" << s.x << " Z" << s.z << " B" << s.b_deg << " C" << s.c_deg
            << " F" << std::setprecision(cfg.feed_decimals) << inverse_time
            << std::setprecision(cfg.coordinate_decimals) << "\n";
    }
    out << "M5\nM30\n";
    return out.str();
}

} // namespace project_a
