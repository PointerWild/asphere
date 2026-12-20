#pragma once

#include <array>
#include <filesystem>
#include <string>

namespace r01 {

constexpr double kPi = 3.141592653589793238462643383279502884;

struct Config {
    double R0{};
    double K{};
    std::array<double, 10> A{}; // A[0] = A2, A[9] = A20
    double asphere_end_diameter{};
    double workpiece_transition_radius{};
    double platform_start_diameter{};
    double polish_diameter{};
    double tool_R2{};
    double tool_outer_diameter{};

    double asphere_end_radius() const noexcept { return asphere_end_diameter * 0.5; }
    double platform_start_radius() const noexcept { return platform_start_diameter * 0.5; }
    double polish_radius() const noexcept { return polish_diameter * 0.5; }
};

struct Vec2 {
    double r{};
    double z{};
};

struct Vec3 {
    double x{};
    double y{};
    double z{};
};

struct SurfaceEval {
    double radicand{};
    double sag{};
    double d1{};
    double d2{};
    double normal_r{};
    double normal_z{};
    double kappa_meridional{};
    double kappa_circumferential{};
};

struct ArcCandidate {
    double radius{};
    double center_r{};
    double center_z{};
    double start_angle_rad{};
    double tangent_r{};
    double tangent_z{};
    double platform_r{};
    double platform_z{};
    double platform_slope{};
    double platform_tangent_angle_deg{};
    double radial_mismatch{};
    double asphere_curvature{};
    double circle_curvature{};
    double curvature_mismatch{};
    double parameter_at_platform{};
};

struct ToolCapCandidate {
    double sphere_radius{};
    double chord_diameter{};
    double base_radius{};
    double center_to_base_plane{};
    double cap_sag{};
    double boundary_half_angle_deg{};
};

struct ContactCandidate {
    Vec2 workpiece_contact{};
    Vec2 tool_center{};
    Vec2 tool_axis{};
    Vec2 tool_base_center{};
    double contact_residual{};
    double normal_dot{};
    double tool_axis_angle_deg{};
};

Config loadConfig(const std::filesystem::path& path);
SurfaceEval evaluateAsphere(const Config& cfg, double r);
double mathematicalDomainRadius(const Config& cfg);

ArcCandidate buildArcCandidate(const Config& cfg, double radius);
Vec2 arcPoint(const ArcCandidate& arc, double t);
Vec2 arcPointAtRadius(const ArcCandidate& arc, double r);
double arcParameterAtRadius(const ArcCandidate& arc, double r);
double radiusRequiredForHorizontalPlatform(const Config& cfg);

ToolCapCandidate buildSphericalCapCandidate(double sphere_radius, double chord_diameter);
Vec3 sphericalCapPoint(const ToolCapCandidate& cap, double rho, double phi);
Vec3 sphericalCapNormal(const ToolCapCandidate& cap, double rho, double phi);

ContactCandidate buildApexContactCandidate(const Config& cfg, double r,
                                           double tool_radius,
                                           bool shared_numeric_unit_assumption);

void generateOutputs(const Config& cfg, const std::filesystem::path& output_dir,
                     bool candidate_contact_assume_shared_unit);

} // namespace r01
