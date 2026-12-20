#include "project_a.hpp"
#include "panasonic_gm5_postprocessor.hpp"
#include "gcode_postprocessor.hpp"
#include "simulation_engine.hpp"
#include "tool_geometry.hpp"
#include "coordinate_system.hpp"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace project_a;

namespace {
int assertions = 0;
void check(bool condition, const std::string& message) {
    ++assertions;
    if (!condition) throw std::runtime_error("ASSERTION FAILED: " + message);
}
void near(double actual, double expected, double tolerance, const std::string& message) {
    check(std::abs(actual - expected) <= tolerance, message + " actual=" + std::to_string(actual) + " expected=" + std::to_string(expected));
}
}

int main() {
    try {
        const auto root = std::filesystem::path(PROJECT_A_SOURCE_DIR);
        const Config cfg = loadConfig(root / "config/legacy/customer_part_a.ini");
        check(cfg.object_id == "WORKPIECE_ASPHERE", "customer object ID");
        check(cfg.A[1] == -5.62133110e-3, "A4 loaded exactly");
        check(cfg.A[6] == -7.77312750e-9, "A14 loaded exactly");
        check(cfg.A[7] == 0.0 && cfg.A[8] == 0.0 && cfg.A[9] == 0.0, "A16/A18/A20 explicit zeros retained");
        near(cfg.tool_shape_R2, 2.0, 0.0, "separate tool R2 retained as unresolved data");
        near(cfg.cantilever_distance_mm, 67.0, 0.0, "67 mm cantilever retained as scalar only");
        near(cfg.controller_sync_compensation_ms, 0.5, 0.0, "0.5 ms synchronization claim retained");
        near(cfg.removal_amount_um_per_time_unit, 0.01, 0.0, "0.01 um per unknown time unit retained");

        const auto p1 = evaluateAsphere(cfg, 1.0);
        const auto p3 = evaluateAsphere(cfg, 3.0);
        near(p1.sag, 0.2068, 2.7e-5, "drawing ASP coordinate at r=1");
        near(p3.sag, 1.5231, 2.6e-5, "drawing ASP coordinate at r=3");
        WorkpieceCoordinateSystem workpiece_frame;
        SurfaceCoordinateSystem surface_frame;
        VirtualMachineCoordinateSystem virtual_machine_frame;
        const auto point = workpiece_frame.surfacePoint(cfg, 1.0, 0.0);
        near(point.x, 1.0, 1e-14, "workpiece local frame radial x");
        near(point.y, 0.0, 1e-14, "workpiece local frame y at phi zero");
        near(point.z, p1.sag, 1e-14, "workpiece local frame sag");
        const auto normal3 = surface_frame.positiveLocalZNormal(cfg, 1.0, 0.0);
        near(std::sqrt(normal3.x * normal3.x + normal3.y * normal3.y + normal3.z * normal3.z), 1.0, 1e-14, "3D surface normal unit length");
        const auto virtual_point = virtual_machine_frame.mapReferencePoint(cfg, 1.0, 0.5);
        near(virtual_point.c_deg, 600.0, 1e-12, "virtual frame C coordinate");
        CoordinateTransformation blocked_transform;
        check(!blocked_transform.available(), "physical transform remains unavailable");
        bool rejected_blocked_transform = false;
        try { (void)blocked_transform.apply(point); }
        catch (const std::exception&) { rejected_blocked_transform = true; }
        check(rejected_blocked_transform, "blocked physical transform fails closed");
        RigidTransform3 identity_fixture;
        identity_fixture.rotation = {1,0,0, 0,1,0, 0,0,1};
        CoordinateTransformation generic_identity(identity_fixture);
        const auto identity_point = generic_identity.apply(point);
        near(identity_point.x, point.x, 1e-14, "generic SE3 identity fixture x");
        RigidTransform3 invalid_fixture;
        invalid_fixture.rotation = {1,0,0, 0,2,0, 0,0,1};
        bool rejected_invalid_transform = false;
        try { (void)CoordinateTransformation(invalid_fixture).apply(point); }
        catch (const std::exception&) { rejected_invalid_transform = true; }
        check(rejected_invalid_transform, "reject non-orthonormal rigid transform");

        const auto p = evaluateAsphere(cfg, 4.15);
        near(p.q, 0.09965128038466375, 2e-14, "conic q independent reference");
        near(p.sag, 2.592040248593195, 2e-13, "sag independent high precision reference");
        near(p.d1, 1.512933739811744, 2e-13, "first derivative independent high precision reference");
        near(p.d2, 5.818351352347597, 2e-12, "second derivative independent high precision reference");
        near(p.d3, 66.23172002847584, 2e-10, "third derivative independent high precision reference");
        near(std::hypot(p.normal_r, p.normal_z), 1.0, 1e-14, "normal unit length");
        check(mathematicalDomainRadius(cfg) > cfg.conditional_asphere_end_radius, "conditional endpoint inside real conic domain");
        bool rejected_boundary = false;
        try { (void)evaluateAsphere(cfg, mathematicalDomainRadius(cfg)); }
        catch (const std::exception&) { rejected_boundary = true; }
        check(rejected_boundary, "reject conic singular boundary for finite-derivative path calculations");
        bool rejected_domain = false;
        try { (void)evaluateAsphere(cfg, mathematicalDomainRadius(cfg) + 1e-3); }
        catch (const std::exception&) { rejected_domain = true; }
        check(rejected_domain, "reject outside conic domain");

        const double h = 1e-5;
        const auto pm = evaluateAsphere(cfg, 4.15 - h);
        const auto pp = evaluateAsphere(cfg, 4.15 + h);
        near((pp.sag - pm.sag) / (2.0 * h), p.d1, 2e-7, "first derivative central difference");
        near((pp.d1 - pm.d1) / (2.0 * h), p.d2, 2e-6, "second derivative central difference");

        const auto tr = generateTrajectory(cfg, 0.1);
        check(tr.samples.size() > 1000, "trajectory dense enough for interpolation");
        check(tr.radial_acceleration_mm_s2 <= cfg.virtual_radial_acceleration_mm_s2 + 1e-12, "radial acceleration follows explicit virtual policy cap");
        near(tr.samples.front().r, 0.0, 1e-14, "trajectory starts at vertex");
        near(tr.samples.back().r, 4.15, 1e-12, "trajectory ends at conditional ASP radius");
        check(tr.samples.back().r <= 4.15 + 1e-12, "trajectory does not exceed conditional endpoint");
        check(tr.samples.back().time_s > tr.samples.front().time_s, "trajectory time increases");
        check(tr.samples.front().x_velocity < tr.samples[tr.samples.size() / 2].x_velocity, "X axis has acceleration phase");
        check(tr.samples.back().x_velocity < tr.samples[tr.samples.size() / 2].x_velocity, "X axis has deceleration phase");
        double z_v_min = 1e300, z_v_max = -1e300, b_v_min = 1e300, b_v_max = -1e300;
        for (const auto& s : tr.samples) { z_v_min = std::min(z_v_min, s.z_velocity); z_v_max = std::max(z_v_max, s.z_velocity); b_v_min = std::min(b_v_min, s.b_velocity_deg_s); b_v_max = std::max(b_v_max, s.b_velocity_deg_s); }
        check(z_v_max - z_v_min > 1e-4, "Z velocity is non-uniform along the asphere profile");
        check(b_v_max - b_v_min > 1e-3, "B velocity is non-uniform along the normal-angle profile");
        for (const auto& s : tr.samples) {
            check(std::abs(s.x_velocity) <= cfg.x_max_velocity + 1e-8, "X velocity limit");
            check(std::abs(s.z_velocity) <= cfg.z_max_velocity + 1e-8, "Z velocity limit");
            check(std::abs(s.b_velocity_deg_s) <= cfg.b_max_velocity + 1e-8, "B velocity limit");
            check(std::abs(s.x_acceleration) <= cfg.x_max_acceleration + 1e-7, "X acceleration limit");
            check(std::abs(s.z_acceleration) <= cfg.z_max_acceleration + 1e-7, "Z acceleration limit");
            check(std::abs(s.b_acceleration_deg_s2) <= cfg.b_max_acceleration + 1e-7, "B acceleration limit");
            near(s.c_velocity_deg_s, 1200.0, 1e-12, "C constant angular velocity");
            near(s.workpiece_rpm, 200.0, 1e-12, "workpiece virtual rpm");
            near(s.tool_rpm, 200.0, 1e-12, "tool virtual rpm");
        }
        near(tr.samples.back().c_deg, 1200.0 * tr.duration_s, 1e-8, "C unwrapped angle");

        const auto sim = runVirtualPlayback(cfg, tr);
        check(sim.playback_pass, "virtual playback integrity");
        check(sim.collision_status == "NOT_EVALUATED_TOOL_GEOMETRY_UNKNOWN", "collision status remains not evaluated");
        ToolGeometryStatus tool{cfg.tool_outer_diameter, cfg.tool_installation_angle_deg, false, false, false, "UNKNOWN", "UNKNOWN"};
        check(!tool.mayApplyCompensation(), "unknown tool geometry blocks compensation");
        const auto gm5 = PanasonicGM5PostProcessor::inspectReadiness();
        check(!gm5.generated && gm5.status == "BLOCKED", "GM5 postprocessor fail-closed gate");
        check(!PanasonicGM5PostProcessor::generateNativeCn().generated, "GM5 native generation disabled");
        bool rejected_gm5_dialect = false;
        try { (void)GCodePostProcessor::emit(ControllerDialect::PanasonicAGM5CHE032T, cfg, tr, true); }
        catch (const std::exception&) { rejected_gm5_dialect = true; }
        check(rejected_gm5_dialect, "GM5 dialect postprocessing blocked by evidence gate");

        bool rejected_no_unit_assumption = false;
        try { (void)generateGcode(cfg, tr, false); }
        catch (const std::exception&) { rejected_no_unit_assumption = true; }
        check(rejected_no_unit_assumption, "CN generation rejects missing mm simulation assumption");
        const auto gcode = GCodePostProcessor::emit(ControllerDialect::CustomerSimGcodeV1, cfg, tr, true);
        check(gcode.find("G21") != std::string::npos && gcode.find("G90") != std::string::npos && gcode.find("G93") != std::string::npos, "required G-code modes");
        check(gcode.find("M3 S200") != std::string::npos, "tool spindle command");
        check(gcode.find("OFFLINE_TEST_BEGIN") == std::string::npos && gcode.find("OFFLINE_TEST_END") == std::string::npos, "no forbidden wrapper markers");
        const auto parsed = parseGcode(gcode);
        check(parsed.samples.size() == tr.samples.size(), "independent parser node count");
        check(parsed.segments.size() + 1 == tr.samples.size(), "independent parser segment count");
        near(parsed.declared_workpiece_rpm, 200.0, 1e-8, "parser reconstructed workpiece rpm");
        near(parsed.declared_tool_rpm, 200.0, 1e-12, "parser reconstructed tool rpm");
        const auto verification = verifyGcode(cfg, tr, gcode, parsed);
        check(verification.pass, "full offline G-code round-trip verification: " + verification.detail);
        check(verification.midpoint_z_chord_error.max_abs < 1e-5, "Z chordal error below threshold");
        check(verification.midpoint_b_chord_error.max_abs < 1e-3, "B chordal error below threshold");

        bool rejected_missing_header = false;
        try { (void)parseGcode("G21\nG90\nM30\n"); }
        catch (const std::exception&) { rejected_missing_header = true; }
        check(rejected_missing_header, "parser rejects missing safety metadata");
        std::string missing_f = gcode;
        const auto first_g1 = missing_f.find("G1 ");
        const auto f_pos = missing_f.find(" F", first_g1);
        check(first_g1 != std::string::npos && f_pos != std::string::npos, "test fixture has G1 and F");
        const auto line_end = missing_f.find('\n', f_pos);
        missing_f.erase(f_pos, (line_end == std::string::npos ? missing_f.size() : line_end) - f_pos);
        bool rejected_missing_f = false;
        try { (void)parseGcode(missing_f); }
        catch (const std::exception&) { rejected_missing_f = true; }
        check(rejected_missing_f, "parser rejects G93 G1 without F");

        bool rejected_wrapper = false;
        try { (void)parseGcode(gcode + "(OFFLINE_TEST_BEGIN)\n"); }
        catch (const std::exception&) { rejected_wrapper = true; }
        check(rejected_wrapper, "parser rejects forbidden wrapper marker");

        std::cout << "PASS assertions=" << assertions << " trajectory_samples=" << tr.samples.size()
                  << " duration_s=" << tr.duration_s << "\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
