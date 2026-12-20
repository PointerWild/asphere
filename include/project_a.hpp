#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <map>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace project_a {

constexpr double kPi = 3.141592653589793238462643383279502884;

enum class PathMode { LegacyHalfDiameter, FullDiameter };

// CFG01: fixed offline format and resource contracts, not editable safety permissions.
inline constexpr int kR02CoordinateDecimals = 9;
inline constexpr std::uint64_t kR02FirstLine = 10, kR02DatumLine = 15, kR02LineStep = 10;
inline constexpr std::size_t kMaxTrajectorySegments = 2000000;
inline constexpr std::size_t kMaxCandidateSegments = 250000; // additional CSV/NC memory envelope; offline resource policy
inline constexpr std::size_t kDefaultConstraintCheckCount = 2001;
inline constexpr int kDefaultSearchIterations = 80;
inline constexpr double kDefaultAccelerationSafetyFactor = 0.5;
// Inherited independent R02 midpoint fixture thresholds; CFG01 makes them a prepublication check.
inline constexpr double kInheritedMidpointZLimitMm = 1e-5;
inline constexpr double kInheritedMidpointBLimitDeg = 1e-3;
inline constexpr double kConditionalAspRadiusLimit = 4.15; // frozen R02 evidence boundary

struct Config {
    bool cfg01{false};
    bool parametric_b_sim{false}; // explicit hypothetical B-on-workpiece, offset along local +Z
    bool xzb_candidate{false};
    bool cap_gauge_sim{false}; // explicit hypothetical fixed-axis spherical cap and gauge datum
    std::optional<double> virtual_feed_mm_s;
    std::optional<double> target_x_midpoint_error_mm;
    std::optional<double> target_z_midpoint_error_mm;
    std::size_t geometry_sample_count{501};
    std::size_t constraint_check_count{kDefaultConstraintCheckCount};
    int velocity_search_max_iterations{kDefaultSearchIterations};
    double acceleration_safety_factor{kDefaultAccelerationSafetyFactor};
    std::size_t max_trajectory_segments{kMaxTrajectorySegments};
    std::string output_directory{"outputs"};
    std::map<std::string,std::string> input_fields; // resolved input metadata for provenance, not a second runtime source
    std::string source_sha256;
    std::string source_config_text;
    std::map<std::string,std::string> legacy_defaults;
    PathMode path_mode{PathMode::LegacyHalfDiameter};
    double machining_diameter{}; // Explicit R02 conditional simulation diameter; no default physical diameter.
    bool fullDiameter() const noexcept { return path_mode == PathMode::FullDiameter; }
    std::string object_id{"WORKPIECE_ASPHERE"};
    std::string source_image{"test_part.png"};
    std::string length_unit{"UNCONFIRMED"};
    double R0{2.377203};
    double K{-0.7045751};
    std::array<double, 10> A{}; // A[0] = A2, A[9] = A20
    double connection_radius{2.0};
    double connection_radius_start_diameter{8.3};
    double polish_diameter{19.0};
    double platform_start_diameter{11.6};
    double vertex_to_B_axis_center_distance{84.899};
    double conditional_asphere_end_radius{4.15};
    double tool_outer_diameter{3.0};
    double tool_installation_angle_deg{45.0};
    double tool_shape_R2{2.0};
    double tool_workface_inclination_deg{45.0};
    double cantilever_distance_mm{67.0};
    double b_axis_actual_rotation_center_offset_um{5.0};
    double workpiece_axis_actual_rotation_center_offset_um{5.0};
    double controller_sync_compensation_ms{0.5};
    double removal_amount_um_per_time_unit{0.01};
    double workpiece_rpm{200.0};
    double tool_rpm{200.0};
    double x_max_velocity{250.0};
    double x_max_acceleration{1250.0};
    double z_max_velocity{250.0};
    double z_max_acceleration{1250.0};
    double b_max_velocity{120.0};
    double b_max_acceleration{600.0};
    double c_speed_deg_s{1200.0};
    double sample_period_s{0.005};
    double virtual_radial_acceleration_mm_s2{1.0};
    int coordinate_decimals{9};
    int feed_decimals{12};
};

struct AspherePoint {
    double q{};
    double sag{};
    double d1{};
    double d2{};
    double d3{};
    double normal_r{};
    double normal_z{};
    double normal_angle_deg{};
};

struct Sample {
    double fk_residual_mm{}, alignment_error{};
    double time_s{};
    double path_coordinate{}; // signed meridian, never machine X
    double r{}; // Nonnegative physical radial coordinate; x is signed in full mode.
    double radial_velocity{}; // Legacy name: monotone signed-path progress rate in R02, not d|x|/dt.
    double radial_acceleration{}; // Monotone path progress acceleration in R02.
    double x{};
    double z{};
    double b_deg{};
    double c_deg{};
    double x_velocity{};
    double z_velocity{};
    double b_velocity_deg_s{};
    double c_velocity_deg_s{};
    double x_acceleration{};
    double z_acceleration{};
    double b_acceleration_deg_s2{};
    double c_acceleration_deg_s2{};
    double workpiece_rpm{};
    double tool_rpm{};
};

struct Trajectory {
    std::vector<Sample> samples;
    double duration_s{};
    double radial_feed_limit_mm_s{};
    double radial_acceleration_mm_s2{};
    double acceleration_time_s{};
    double cruise_time_s{};
    double sample_period_s{};
    std::size_t constraint_points_per_scan{};
    int velocity_search_iterations_executed{};
};

struct ParsedSample {
    double time_s{};
    double x{};
    double z{};
    double b_deg{};
    double c_deg{};
    double tool_rpm{};
};

struct ParsedSegment {
    double start_time_s{};
    double duration_s{};
    double x0{}, z0{}, b0_deg{}, c0_deg{};
    double x1{}, z1{}, b1_deg{}, c1_deg{};
    double feed_inverse_min{};
    double tool_rpm{};
};

struct ParsedProgram {
    std::vector<ParsedSample> samples;
    std::vector<ParsedSegment> segments;
    bool saw_g56{false};
    bool numbered_r02{false};
    double datum_x{}, datum_z{};
    bool saw_g21{false};
    bool saw_g90{false};
    bool saw_g93{false};
    bool saw_m3{false};
    bool saw_m5{false};
    bool saw_m30{false};
    bool simulation_only{false};
    bool production_approved_false{false};
    bool machine_export_false{false};
    double declared_workpiece_rpm{};
    double declared_tool_rpm{};
};

struct AxisMetrics {
    double max_abs{};
    double rms{};
};

struct Verification {
    bool pass{false};
    bool axes_complete{false};
    bool time_reconstruction{false};
    bool spindle_independence{false};
    bool c_constant_speed{false};
    bool velocity_limits{false};
    bool acceleration_limits{false};
    bool quantization_ok{false};
    bool forbidden_markers_absent{false};
    AxisMetrics x_position_error;
    AxisMetrics z_position_error;
    AxisMetrics b_position_error;
    AxisMetrics c_position_error;
    AxisMetrics midpoint_x_chord_error;
    AxisMetrics midpoint_z_chord_error;
    AxisMetrics midpoint_b_chord_error;
    AxisMetrics midpoint_c_chord_error;
    double max_time_error_s{};
    double max_x_velocity{};
    double max_z_velocity{};
    double max_b_velocity_deg_s{};
    double max_c_velocity_deg_s{};
    double max_x_acceleration{};
    double max_z_acceleration{};
    double max_b_acceleration_deg_s2{};
    double max_c_acceleration_deg_s2{};
    double max_workpiece_rpm_error{};
    double max_tool_rpm_error{};
    std::string detail;
};

void writeRunEvidence(const Config&,const Trajectory&,const Verification&,const std::string&);
void writeProfileCandidates(const Config&);
Config loadConfig(const std::filesystem::path& path, std::filesystem::path* attempt=nullptr);
Config loadConfigText(const std::string& text, std::filesystem::path* attempt=nullptr);
std::string effectiveConfigText(const Config& cfg);
std::string sha256(const std::string& bytes);
void validateConfig(const Config& cfg);
AspherePoint evaluateAsphere(const Config& cfg, double r);
AspherePoint evaluateSignedMeridian(const Config& cfg, double x);
double pathRadius(const Config& cfg);
double mathematicalDomainRadius(const Config& cfg);
Trajectory generateTrajectory(const Config& cfg, double radial_feed_mm_s);
Sample evaluateTrajectoryAtTime(const Config& cfg, const Trajectory& tr, double time_s);
std::string generateXZBCandidate(const Config&, const Trajectory&, bool);
Verification verifyXZBCandidate(const Config&, const Trajectory&, const std::string&);
std::string generateR02Gcode(const Config& cfg, const Trajectory& tr, bool assumed_mm);
std::string generateGcode(const Config& cfg, const Trajectory& tr, bool assumed_mm);
ParsedProgram parseGcode(const std::string& text);
Verification verifyGcode(const Config& cfg, const Trajectory& tr,
                         const std::string& gcode_text, const ParsedProgram& parsed);

void writeTextFile(const std::filesystem::path& path, const std::string& text);
std::string readTextFile(const std::filesystem::path& path);
void writeGeometryCsv(const Config& cfg, const std::filesystem::path& path,
                      std::size_t sample_count = 501);
void writeContactCandidateCsv(const Config& cfg, const Trajectory& tr, const std::filesystem::path& path);
void writeTrajectoryCsv(const Trajectory& tr, const std::filesystem::path& path);
void writeDynamicsCsv(const Trajectory& tr, const std::filesystem::path& path);
void writeVerificationReport(const Config& cfg, const Trajectory& tr,
                             const Verification& verification,
                             const std::filesystem::path& path,
                             bool assumed_mm);
void writeAcceptanceReport(const Config& cfg, const std::filesystem::path& path,
                           const Verification* verification,
                           double radial_feed_mm_s, bool assumed_mm);

} // namespace project_a
