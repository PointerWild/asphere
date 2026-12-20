#include "project_a.hpp"

#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace project_a {

void writeTextFile(const std::filesystem::path& path, const std::string& text) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("cannot create file: " + path.string());
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    out.close();
    if (!out) throw std::runtime_error("failed writing file: " + path.string());
}

std::string readTextFile(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read file: " + path.string());
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

void writeGeometryCsv(const Config& cfg, const std::filesystem::path& path, std::size_t sample_count) {
    if (sample_count < 2) throw std::runtime_error("geometry CSV requires at least two samples");
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << (cfg.fullDiameter() ? "signed_meridian_numeric" : "r_numeric") << ",unit_status,q,sag_numeric,d1,d2,d3," << (cfg.fullDiameter() ? "normal_x" : "normal_r") << ",normal_z,normal_angle_deg\n";
    out << std::setprecision(17);
    for (std::size_t i = 0; i < sample_count; ++i) {
        const double r = pathRadius(cfg) * static_cast<double>(i) / static_cast<double>(sample_count - 1);
        const double x = cfg.fullDiameter() ? ((sample_count%2!=0 && i==sample_count/2) ? 0.0 : 2.0*r-pathRadius(cfg)) : r;
        const auto p = cfg.fullDiameter() ? evaluateSignedMeridian(cfg, x) : evaluateAsphere(cfg, r);
        out << x << ',' << cfg.length_unit << ',' << p.q << ',' << p.sag << ',' << p.d1 << ',' << p.d2 << ','
            << p.d3 << ',' << p.normal_r << ',' << p.normal_z << ',' << p.normal_angle_deg << '\n';
    }
    writeTextFile(path, out.str());
}

void writeContactCandidateCsv(const Config& cfg, const Trajectory& tr, const std::filesystem::path& path) {
    if (!cfg.fullDiameter()) throw std::runtime_error("R02 full diameter required");
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "time_s,signed_x_mm_assumption,radius_mm_assumption,sag_mm_assumption,normal_x,normal_z,scope\n";
    out << std::setprecision(17);
    for (const auto& s : tr.samples) {
        const double u=cfg.parametric_b_sim?s.path_coordinate:s.x;
        const auto v=evaluateSignedMeridian(cfg,u);
        out << s.time_s << ',' << u << ',' << s.r << ',' << v.sag << ',' << v.normal_r << ',' << v.normal_z << ",GEOMETRIC_CONTACT_CANDIDATE_ONLY\n";
    }
    writeTextFile(path,out.str());
}

void writeTrajectoryCsv(const Trajectory& tr, const std::filesystem::path& path) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "time_s,r_numeric,x_virtual_mm_assumption,z_virtual_mm_assumption,b_virtual_deg,c_unwrapped_deg,"
           "x_velocity_mm_s,z_velocity_mm_s,b_velocity_deg_s,c_velocity_deg_s,"
           "x_acceleration_mm_s2,z_acceleration_mm_s2,b_acceleration_deg_s2,c_acceleration_deg_s2,"
           "workpiece_rpm_virtual,tool_rpm_virtual\n";
    out << std::setprecision(17);
    for (const auto& s : tr.samples) {
        out << s.time_s << ',' << s.r << ',' << s.x << ',' << s.z << ',' << s.b_deg << ',' << s.c_deg << ','
            << s.x_velocity << ',' << s.z_velocity << ',' << s.b_velocity_deg_s << ',' << s.c_velocity_deg_s << ','
            << s.x_acceleration << ',' << s.z_acceleration << ',' << s.b_acceleration_deg_s2 << ','
            << s.c_acceleration_deg_s2 << ',' << s.workpiece_rpm << ',' << s.tool_rpm << '\n';
    }
    writeTextFile(path, out.str());
}

void writeDynamicsCsv(const Trajectory& tr, const std::filesystem::path& path) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "time_s,x_velocity,z_velocity,b_velocity_deg_s,c_velocity_deg_s,x_acceleration,z_acceleration,"
           "b_acceleration_deg_s2,c_acceleration_deg_s2,workpiece_rpm,tool_rpm\n";
    out << std::setprecision(17);
    for (const auto& s : tr.samples) {
        out << s.time_s << ',' << s.x_velocity << ',' << s.z_velocity << ',' << s.b_velocity_deg_s << ','
            << s.c_velocity_deg_s << ',' << s.x_acceleration << ',' << s.z_acceleration << ','
            << s.b_acceleration_deg_s2 << ',' << s.c_acceleration_deg_s2 << ',' << s.workpiece_rpm << ','
            << s.tool_rpm << '\n';
    }
    writeTextFile(path, out.str());
}

void writeVerificationReport(const Config& cfg, const Trajectory& tr,
                             const Verification& v, const std::filesystem::path& path,
                             bool assumed_mm) {
    std::ostringstream out;
    out << "# Project Code A — G-code Round-trip Validation\n\n";
    out << "**Result: " << (v.pass ? "PASS — OFFLINE SIMULATION DIALECT ONLY" : "FAIL") << "**\n\n";
    out << "- Sample count: " << tr.samples.size() << "\n- Duration: " << tr.duration_s << " s\n";
    out << "- Dialect: `" << (cfg.fullDiameter() ? "CUSTOMER_SIM_GCODE_R02" : "CUSTOMER_SIM_GCODE_V1") << "`\n- File status: `SIMULATION_ONLY`\n- Length unit: "
        << (assumed_mm ? "MM ASSUMPTION FOR SIMULATION" : "UNCONFIRMED") << "\n";
    out << "- Tool compensation: `NOT_APPLIED`\n- Physical axis mapping: `BLOCKED`\n- GM5 native compatibility: `BLOCKED`\n- Production approval: `NO-GO`\n\n";
    out << "## Checks\n\n| Check | Result |\n|---|---|\n";
    out << "| X/Z/B/C axis completeness | " << (v.axes_complete ? "PASS" : "FAIL") << " |\n";
    out << "| G93 inverse-time reconstruction | " << (v.time_reconstruction ? "PASS" : "FAIL") << " |\n";
    out << "| Separate tool/workpiece spindle semantics | " << (v.spindle_independence ? "PASS" : "FAIL") << " |\n";
    out << "| Workpiece C speed | " << (v.c_constant_speed ? "PASS" : "FAIL") << " |\n";
    out << "| Virtual velocity limits | " << (v.velocity_limits ? "PASS" : "FAIL") << " |\n";
    out << "| Virtual acceleration limits | " << (v.acceleration_limits ? "PASS" : "FAIL") << " |\n";
    out << "| Coordinate quantization | " << (v.quantization_ok ? "PASS" : "FAIL") << " |\n";
    out << "| Forbidden wrapper markers absent | " << (v.forbidden_markers_absent ? "PASS" : "FAIL") << " |\n\n";
    out << "## Position round-trip errors at parsed nodes\n\n| Axis | Max absolute error | RMS error |\n|---|---:|---:|\n";
    out << std::setprecision(12);
    out << "| X | " << v.x_position_error.max_abs << " | " << v.x_position_error.rms << " |\n";
    out << "| Z | " << v.z_position_error.max_abs << " | " << v.z_position_error.rms << " |\n";
    out << "| B | " << v.b_position_error.max_abs << " | " << v.b_position_error.rms << " |\n";
    out << "| C | " << v.c_position_error.max_abs << " | " << v.c_position_error.rms << " |\n\n";
    out << "## Linear interpolation midpoint deviation from analytic reference\n\n| Axis | Max absolute deviation | RMS deviation |\n|---|---:|---:|\n";
    out << "| X | " << v.midpoint_x_chord_error.max_abs << " | " << v.midpoint_x_chord_error.rms << " |\n";
    out << "| Z | " << v.midpoint_z_chord_error.max_abs << " | " << v.midpoint_z_chord_error.rms << " |\n";
    out << "| B | " << v.midpoint_b_chord_error.max_abs << " | " << v.midpoint_b_chord_error.rms << " |\n";
    out << "| C | " << v.midpoint_c_chord_error.max_abs << " | " << v.midpoint_c_chord_error.rms << " |\n\n";
    out << "## Reconstructed dynamic maxima\n\n";
    out << "- Max |X velocity|: " << v.max_x_velocity << " mm/s (virtual limit " << cfg.x_max_velocity << ")\n";
    out << "- Max |Z velocity|: " << v.max_z_velocity << " mm/s (virtual limit " << cfg.z_max_velocity << ")\n";
    out << "- Max |B velocity|: " << v.max_b_velocity_deg_s << " deg/s (virtual limit " << cfg.b_max_velocity << ")\n";
    out << "- Max |C velocity|: " << v.max_c_velocity_deg_s << " deg/s (target " << cfg.c_speed_deg_s << ")\n";
    out << "- Max |X acceleration|: " << v.max_x_acceleration << " mm/s^2 (virtual limit " << cfg.x_max_acceleration << ")\n";
    out << "- Max |Z acceleration|: " << v.max_z_acceleration << " mm/s^2 (virtual limit " << cfg.z_max_acceleration << ")\n";
    out << "- Max |B acceleration|: " << v.max_b_acceleration_deg_s2 << " deg/s^2 (virtual limit " << cfg.b_max_acceleration << ")\n";
    out << "- Max |C acceleration|: " << v.max_c_acceleration_deg_s2 << " deg/s^2\n";
    out << "- Max workpiece rpm error: " << v.max_workpiece_rpm_error << " rpm\n";
    out << "- Max tool rpm error: " << v.max_tool_rpm_error << " rpm\n";
    out << "- Max reconstructed time error: " << v.max_time_error_s << " s\n\n";
    out << "## Interpretation\n\n";
    out << "The parser independently tokenizes the written file, reconstructs each G93 block duration as 60/F seconds, "
           "and reconstructs X/Z/B/C positions. Midpoint deviations measure the chordal approximation between "
           "successive linear interpolation blocks. This is a software-level offline verification only. It does not "
           "measure controller interpolation, servo following, mechanical accuracy, tool contact, or material removal.\n\n";
    out << v.detail << "\n";
    writeTextFile(path, out.str());
}

void writeAcceptanceReport(const Config& cfg, const std::filesystem::path& path,
                           const Verification* v, double feed, bool assumed_mm) {
    std::ostringstream out;
    out << "# PROJECT CODE A — Acceptance Report\n\n";
    out << "**Overall status: " << (v == nullptr ? "PARTIAL PASS — GEOMETRY/BUILD ONLY" : (v->pass ? "PARTIAL PASS — OFFLINE CN VERIFIED; MACHINE USE BLOCKED" : "FAIL — OFFLINE VERIFICATION FAILED")) << "**\n\n";
    out << "## Scope and provenance\n\n";
    out << "- Customer object: `" << cfg.object_id << "`\n";
    out << "- Drawing source: `" << cfg.source_image << "`\n";
    out << "- Length unit in source: `" << cfg.length_unit << "`\n";
    out << "- Explicit simulation unit assumption used: " << (assumed_mm ? "YES — mm" : "NO") << "\n";
    if (cfg.fullDiameter()) out << "- R02 signed conditional ASP diameter: " << cfg.machining_diameter << " (not confirmed polish diameter; mm simulation assumption)\n";
    out << "- Conditional radial endpoint: " << cfg.conditional_asphere_end_radius << " (at or below frozen conditional ASP radius 4.15; not an approved effective aperture)\n";
    out << "- Mathematical conic domain radius: " << mathematicalDomainRadius(cfg) << " (same numeric length unit as R0)\n";
    out << "- Virtual radial feed: " << (feed > 0.0 ? std::to_string(feed) + " mm/s (explicit demonstration configuration/CLI assumption; not customer process data)" : "NOT PROVIDED") << "\n";
    out << "- Virtual radial acceleration policy: " << cfg.virtual_radial_acceleration_mm_s2 << " mm/s^2 (configuration demonstration assumption, capped by derived virtual axis limits)\n";
    if (feed > 0.0) out << "- Derived radial spiral pitch: " << (feed / (cfg.workpiece_rpm / 60.0)) << " mm/revolution (demonstration only)\n";
    out << "- Workpiece spindle: " << cfg.workpiece_rpm << " rpm (`USER_AUTHORIZED_VIRTUAL`)\n";
    out << "- Tool spindle: " << cfg.tool_rpm << " rpm (`USER_AUTHORIZED_VIRTUAL`)\n\n";
    out << "## Implementation status\n\n| Item | Status | Notes |\n|---|---|---|\n";
    out << "| C++17/CMake standalone project | PASS | No Boost or third-party runtime dependency |\n";
    out << "| Customer coefficient loading | PASS | A2 through A20 retained |\n";
    out << "| Asphere sag/1st/2nd/3rd derivatives | PASS | Analytical implementation; independent regression point in tests |\n";
    out << "| X/Z/B/C virtual reference path | " << (v && v->axes_complete ? "PASS" : "NOT TESTED") << " | Not physical machine coordinates |\n";
    out << "| Non-uniform X/Z/B motion | " << (v && v->velocity_limits ? "PASS" : "NOT TESTED") << " | Acceleration-limited trapezoidal radial time law |\n";
    out << "| Per-axis virtual velocity/acceleration | " << (v && v->velocity_limits && v->acceleration_limits ? "PASS — SAMPLED" : "NOT TESTED/FAIL") << " | Sample/grid/parsed-segment checks; not interval proof |\n";
    out << "| Virtual playback | " << (v ? "PASS" : "NOT TESTED") << " | Sample/time/spindle integrity only |\n";
    out << "| Collision check | NOT EVALUATED | Tool solid/contact geometry unknown |\n";
    out << "| Material removal | NOT EVALUATED | No calibrated TIF/Preston/pressure model |\n";
    out << "| Separate virtual spindle models | " << (v && v->spindle_independence && v->c_constant_speed ? "PASS" : "NOT TESTED") << " | C angle for workpiece; M3 S for tool in simulation dialect |\n";
    out << "| CN offline generation | " << (v ? "PASS" : "NOT TESTED") << " | Private offline dialect only |\n";
    out << "| Independent parser and round-trip | " << (v && v->pass ? "PASS" : "NOT TESTED/FAIL") << " | Parser reads the written text independently |\n";
    out << "| GM5 native compatibility | BLOCKED | No verified site B/C mapping or native mixed-axis postprocessor |\n";
    out << "| Production approval | NO-GO | Physical coordinate frame, tool geometry, calibration and safety validation unresolved |\n\n";
    out << "## Known blockers\n\n";
    out << "1. Drawing length unit and coefficient units are not confirmed; mm is used only when the explicit simulation flag is supplied.\n";
    out << "2. Tool contact profile/effective contact radius and 45-degree angle reference are unknown; tool compensation is not applied.\n";
    out << "3. The 84.899 dimension is a scalar distance only; the 3D B-axis center vector and machine transform are unresolved.\n";
    out << "4. The 8.3 ASP diameter defines a conditional mathematical evaluation endpoint only; the 19 polish diameter exceeds this radius and the transition geometry is incomplete.\n";
    out << "5. Physical X/Z/B/C mapping, physical jerk limits, controller interpolation semantics and a validated GM5 native sample are not established.\n";
    out << "6. Tool R2 from 46(1).png is ambiguous (full sphere/cap/local arc/fillet); if it were a full sphere of radius 2 in the same unit as OD=3, the envelope would conflict. No model is selected.\n";
    out << "7. The separate workface inclination 45 degrees and installation angle 45 degrees have unknown datums and are not composed. The 67 mm cantilever is a scalar distinct from 84.899.\n";
    out << "8. Reported 5 um rotary-center offsets have unresolved measurement semantics; 0.5 ms synchronization compensation has undefined controller function; 0.01 um per unknown time unit is not a calibrated removal model. None is used in the path.\n";
    out << "9. Preston coefficient, pressure, tool influence function and removal model are absent; no material-removal PV/RMS claim is made.\n\n";
    out << "## Safety invariants\n\n`simulation_only=true`  \n`production_approved=false`  \n`allow_machine_export=false`  \n`tool_compensation=NOT_APPLIED`  \n`gm5_native_compatibility=BLOCKED`  \n`PRODUCTION_APPROVAL=NO-GO`\n";
    writeTextFile(path, out.str());
}

} // namespace project_a
