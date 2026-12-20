#include "r01/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace r01 {
namespace {

std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const auto last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

double requiredDouble(const std::map<std::string, std::string>& values,
                      const std::string& key) {
    const auto it = values.find(key);
    if (it == values.end()) throw std::runtime_error("missing config key: " + key);
    std::size_t used = 0;
    const double v = std::stod(it->second, &used);
    if (used != it->second.size() || !std::isfinite(v)) {
        throw std::runtime_error("invalid finite numeric config value: " + key);
    }
    return v;
}

void ensureFinite(double x, const char* name) {
    if (!std::isfinite(x)) throw std::runtime_error(std::string("non-finite value: ") + name);
}

void ensureParent(const std::filesystem::path& p) {
    std::filesystem::create_directories(p.parent_path());
}

std::ofstream openOutput(const std::filesystem::path& p) {
    ensureParent(p);
    std::ofstream out(p, std::ios::binary);
    if (!out) throw std::runtime_error("cannot open output: " + p.string());
    out << std::setprecision(17);
    return out;
}

void writeAsphereProfile(const Config& cfg, const std::filesystem::path& p) {
    auto out = openOutput(p);
    out << "model_status,unit_status,r,sag,dz_dr,d2z_dr2,normal_r,normal_z,kappa_meridional,kappa_circumferential,radicand\n";
    constexpr int n = 500;
    for (int i = 0; i <= n; ++i) {
        const double r = cfg.asphere_end_radius() * static_cast<double>(i) / n;
        const auto e = evaluateAsphere(cfg, r);
        out << "CONDITIONAL_ASPHERE,UNCONFIRMED_DRAWING_UNIT,"
            << r << ',' << e.sag << ',' << e.d1 << ',' << e.d2 << ','
            << e.normal_r << ',' << e.normal_z << ','
            << e.kappa_meridional << ',' << e.kappa_circumferential << ','
            << e.radicand << '\n';
    }
}

void writeAsphereSurface(const Config& cfg, const std::filesystem::path& p) {
    auto out = openOutput(p);
    out << "model_status,r,phi_rad,x,y,z,nx,ny,nz\n";
    constexpr int nr = 41;
    constexpr int np = 36;
    for (int i = 0; i < nr; ++i) {
        const double r = cfg.asphere_end_radius() * static_cast<double>(i) / (nr - 1);
        const auto e = evaluateAsphere(cfg, r);
        for (int j = 0; j < np; ++j) {
            const double phi = 2.0 * kPi * static_cast<double>(j) / np;
            const double cp = std::cos(phi);
            const double sp = std::sin(phi);
            out << "CONDITIONAL_AXISYMMETRIC_SURFACE," << r << ',' << phi << ','
                << r * cp << ',' << r * sp << ',' << e.sag << ','
                << e.normal_r * cp << ',' << e.normal_r * sp << ','
                << e.normal_z << '\n';
        }
    }
}

void writeTransitionCandidates(const Config&, const std::filesystem::path& p,
                               const ArcCandidate& exactR2,
                               const ArcCandidate& fittedRadius) {
    auto out = openOutput(p);
    out << "candidate_id,model_status,t,r,z,radius,center_r,center_z\n";

    for (int i = 0; i <= 100; ++i) {
        const double t = static_cast<double>(i) / 100.0;
        const Vec2 q = arcPoint(exactR2, t);
        out << "ARC_A_EXACT_R2_TO_HORIZONTAL_TANGENCY,CONDITIONAL," << t << ','
            << q.r << ',' << q.z << ',' << exactR2.radius << ','
            << exactR2.center_r << ',' << exactR2.center_z << '\n';
    }
    for (int i = 0; i <= 100; ++i) {
        const double t = static_cast<double>(i) / 100.0;
        const Vec2 q = arcPoint(fittedRadius, t);
        out << "ARC_B_FITTED_RADIUS_TO_DRAWING_PLATFORM,CONDITIONAL," << t << ','
            << q.r << ',' << q.z << ',' << fittedRadius.radius << ','
            << fittedRadius.center_r << ',' << fittedRadius.center_z << '\n';
    }
    const double tEnd = arcParameterAtRadius(exactR2, exactR2.platform_r);
    for (int i = 0; i <= 100; ++i) {
        const double t = tEnd * static_cast<double>(i) / 100.0;
        const Vec2 q = arcPoint(exactR2, t);
        out << "ARC_C_EXACT_R2_CUT_AT_DRAWING_PLATFORM,CONDITIONAL_C0_ONLY_AT_PLATFORM,"
            << t << ',' << q.r << ',' << q.z << ',' << exactR2.radius << ','
            << exactR2.center_r << ',' << exactR2.center_z << '\n';
    }
}

void writePlatformCandidates(const Config& cfg, const std::filesystem::path& p,
                             const ArcCandidate& exactR2,
                             const ArcCandidate& fittedRadius) {
    auto out = openOutput(p);
    out << "candidate_id,model_status,sample_index,r,z,continuity_at_start,endpoint_semantics\n";
    struct PlatformCandidate {
        std::string id;
        double start_r;
        double z;
        std::string continuity;
    };
    const std::vector<PlatformCandidate> candidates = {
        {"PLATFORM_A_AFTER_EXACT_R2_TANGENCY", exactR2.tangent_r, exactR2.tangent_z,
         "C1_AT_ARC_PLATFORM;START_RADIUS_DIFFERS_FROM_DRAWING"},
        {"PLATFORM_B_AFTER_FITTED_RADIUS", fittedRadius.platform_r, fittedRadius.tangent_z,
         "C1_AT_ARC_PLATFORM;RADIUS_IS_NOT_NOMINAL_R2"},
        {"PLATFORM_C_AFTER_EXACT_R2_CUT", exactR2.platform_r, exactR2.platform_z,
         "C0_ONLY;TANGENT_ANGLE_RESIDUAL"}
    };
    for (const auto& c : candidates) {
        for (int i = 0; i <= 100; ++i) {
            const double r = c.start_r + (cfg.polish_radius() - c.start_r) * static_cast<double>(i) / 100.0;
            out << c.id << ",CONDITIONAL," << i << ',' << r << ',' << c.z << ','
                << c.continuity << ",POLISH_DIAMETER_BOUNDARY_ONLY_NOT_PHYSICAL_EDGE\n";
        }
    }
}

void writeCompositeProfiles(const Config& cfg, const std::filesystem::path& p,
                            const ArcCandidate& exactR2,
                            const ArcCandidate& fittedRadius) {
    auto out = openOutput(p);
    out << "candidate_id,segment_id,sample_index,r,z,model_status,unit_status\n";
    auto writeCandidate = [&](const std::string& id, const ArcCandidate& arc, double arcEndT,
                              double platformStartR, double platformZ) {
        for (int i = 0; i <= 500; ++i) {
            const double r = cfg.asphere_end_radius() * static_cast<double>(i) / 500.0;
            out << id << ",ASPHERE," << i << ',' << r << ',' << evaluateAsphere(cfg, r).sag
                << ",CONDITIONAL_CANDIDATE_ONLY,UNCONFIRMED_DRAWING_UNIT\n";
        }
        for (int i = 0; i <= 100; ++i) {
            const double t = arcEndT * static_cast<double>(i) / 100.0;
            const Vec2 q = arcPoint(arc, t);
            out << id << ",TRANSITION_ARC," << i << ',' << q.r << ',' << q.z
                << ",CONDITIONAL_CANDIDATE_ONLY,UNCONFIRMED_DRAWING_UNIT\n";
        }
        for (int i = 0; i <= 100; ++i) {
            const double r = platformStartR + (cfg.polish_radius() - platformStartR) *
                             static_cast<double>(i) / 100.0;
            out << id << ",PLATFORM_CANDIDATE," << i << ',' << r << ',' << platformZ
                << ",CONDITIONAL_CANDIDATE_ONLY,UNCONFIRMED_DRAWING_UNIT\n";
        }
    };
    writeCandidate("PROFILE_A_EXACT_R2_TANGENT_PLATFORM", exactR2, 1.0,
                   exactR2.tangent_r, exactR2.tangent_z);
    writeCandidate("PROFILE_B_FITTED_RADIUS_TANGENT_PLATFORM", fittedRadius, 1.0,
                   fittedRadius.platform_r, fittedRadius.tangent_z);
    writeCandidate("PROFILE_C_EXACT_R2_CUT_AT_PLATFORM", exactR2,
                   exactR2.parameter_at_platform, exactR2.platform_r, exactR2.platform_z);
}

void writeToolCapProfile(const ToolCapCandidate& cap, const std::filesystem::path& p) {
    auto out = openOutput(p);
    out << "candidate_id,model_status,rho,phi_rad,x,y,z,nx,ny,nz,polar_angle_deg\n";
    constexpr int nr = 20;
    constexpr int np = 36;
    for (int i = 0; i <= nr; ++i) {
        const double rho = cap.base_radius * static_cast<double>(i) / nr;
        for (int j = 0; j < np; ++j) {
            const double phi = 2.0 * kPi * static_cast<double>(j) / np;
            const Vec3 q = sphericalCapPoint(cap, rho, phi);
            const Vec3 n = sphericalCapNormal(cap, rho, phi);
            const double polar = std::acos(std::clamp(n.z, -1.0, 1.0)) * 180.0 / kPi;
            out << "TOOL_CAND_02_SPHERICAL_CAP,CONDITIONAL_OD3_AS_CAP_CHORD,"
                << rho << ',' << phi << ',' << q.x << ',' << q.y << ',' << q.z << ','
                << n.x << ',' << n.y << ',' << n.z << ',' << polar << '\n';
        }
    }
}

void writeContactCandidates(const Config& cfg, const ToolCapCandidate& cap,
                            const std::filesystem::path& p, bool enabled) {
    auto out = openOutput(p);
    out << "candidate_id,status,unit_assumption,r,z,normal_r,normal_z,tool_center_r,tool_center_z,"
           "tool_axis_r,tool_axis_z,tool_base_center_r,tool_base_center_z,contact_residual,normal_dot,tool_axis_angle_deg\n";
    if (!enabled) {
        out << "CONTACT_CANDIDATE,BLOCKED,SHARED_LENGTH_UNIT_NOT_AUTHORIZED,,,,,,,,,,,,,\n";
        return;
    }
    constexpr int n = 100;
    for (int i = 0; i <= n; ++i) {
        const double r = cfg.asphere_end_radius() * static_cast<double>(i) / n;
        const auto c = buildApexContactCandidate(cfg, r, cap.sphere_radius, true);
        out << "TOOL_CAND_02_APEX_TANGENCY,CONDITIONAL_ONLY,SHARED_NUMERIC_UNIT_ASSUMPTION,"
            << c.workpiece_contact.r << ',' << c.workpiece_contact.z << ','
            << -c.tool_axis.r << ',' << -c.tool_axis.z << ','
            << c.tool_center.r << ',' << c.tool_center.z << ','
            << c.tool_axis.r << ',' << c.tool_axis.z << ','
            << c.tool_base_center.r << ',' << c.tool_base_center.z << ','
            << c.contact_residual << ',' << c.normal_dot << ','
            << c.tool_axis_angle_deg << '\n';
    }
}

void writeStatus(const Config& cfg, const ToolCapCandidate& cap,
                 const ArcCandidate& exactR2, const ArcCandidate& fittedRadius,
                 const std::filesystem::path& p, bool contactEnabled) {
    auto out = openOutput(p);
    out << "{\n"
        << "  \"project\": \"PROJECT_CODE_A_R01\",\n"
        << "  \"drawing_length_unit\": \"UNCONFIRMED\",\n"
        << "  \"asphere\": \"PASS_CONDITIONAL_MATHEMATICAL_MODEL\",\n"
        << "  \"asphere_endpoint_radius_numeric\": " << cfg.asphere_end_radius() << ",\n"
        << "  \"workpiece_transition\": \"PARTIAL_CONDITIONAL_CANDIDATES_ONLY\",\n"
        << "  \"transition_exact_R2_tangent_radius\": " << exactR2.tangent_r << ",\n"
        << "  \"drawing_platform_start_radius\": " << exactR2.platform_r << ",\n"
        << "  \"exact_R2_radial_mismatch\": " << exactR2.radial_mismatch << ",\n"
        << "  \"fitted_radius_for_platform_tangency\": " << fittedRadius.radius << ",\n"
        << "  \"fitted_radius_relative_difference_percent\": "
        << ((cfg.workpiece_transition_radius - fittedRadius.radius) /
            cfg.workpiece_transition_radius * 100.0) << ",\n"
        << "  \"platform\": \"BLOCKED_HEIGHT_AND_FULL_ENDPOINT_UNDEFINED\",\n"
        << "  \"workpiece_full_profile\": \"BLOCKED_INCOMPLETE_DRAWING_DIMENSION_CHAIN\",\n"
        << "  \"workpiece_closed_solid\": \"BLOCKED\",\n"
        << "  \"tool_candidate_cap\": \"CONDITIONAL_MATHEMATICAL_CANDIDATE\",\n"
        << "  \"tool_cap_radius\": " << cap.sphere_radius << ",\n"
        << "  \"tool_cap_chord_diameter_assumption\": " << cap.chord_diameter << ",\n"
        << "  \"tool_cap_sag\": " << cap.cap_sag << ",\n"
        << "  \"physical_tool_geometry\": \"BLOCKED_TOOL_DRAWING_AND_DATUM_MISSING\",\n"
        << "  \"contact_equations\": \"PASS_MATHEMATICAL_FORMULATION\",\n"
        << "  \"conditional_contact_curve\": \""
        << (contactEnabled ? "CONDITIONAL_SHARED_NUMERIC_UNIT_ASSUMPTION" : "BLOCKED") << "\",\n"
        << "  \"physical_contact_pose\": \"BLOCKED_TOOL_MOUNT_TRANSFORM_MISSING\",\n"
        << "  \"collision\": \"NOT_EVALUATED_TOOL_SOLID_UNKNOWN\",\n"
        << "  \"machine_coordinate_transform\": \"BLOCKED\",\n"
        << "  \"GM5_NATIVE_COMPATIBILITY\": \"BLOCKED_NOT_IN_R01_SCOPE\",\n"
        << "  \"production_approval\": \"NO-GO\"\n"
        << "}\n";
}

} // namespace

Config loadConfig(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot read config: " + path.string());
    std::map<std::string, std::string> values;
    std::string line;
    while (std::getline(in, line)) {
        const auto comment = line.find('#');
        if (comment != std::string::npos) line.erase(comment);
        line = trim(line);
        if (line.empty()) continue;
        const auto pos = line.find('=');
        if (pos == std::string::npos) throw std::runtime_error("invalid config line: " + line);
        values[trim(line.substr(0, pos))] = trim(line.substr(pos + 1));
    }

    Config cfg;
    cfg.R0 = requiredDouble(values, "R0");
    cfg.K = requiredDouble(values, "K");
    for (std::size_t i = 0; i < cfg.A.size(); ++i) {
        cfg.A[i] = requiredDouble(values, "A" + std::to_string(2 * (i + 1)));
    }
    cfg.asphere_end_diameter = requiredDouble(values, "asphere_end_diameter");
    cfg.workpiece_transition_radius = requiredDouble(values, "workpiece_transition_radius");
    cfg.platform_start_diameter = requiredDouble(values, "platform_start_diameter");
    cfg.polish_diameter = requiredDouble(values, "polish_diameter");
    cfg.tool_R2 = requiredDouble(values, "tool_R2");
    cfg.tool_outer_diameter = requiredDouble(values, "tool_outer_diameter");

    if (!(cfg.R0 > 0.0) || !(cfg.asphere_end_diameter > 0.0) ||
        !(cfg.workpiece_transition_radius > 0.0) ||
        !(cfg.platform_start_diameter > 0.0) || !(cfg.polish_diameter > 0.0) ||
        !(cfg.tool_R2 > 0.0) || !(cfg.tool_outer_diameter > 0.0)) {
        throw std::runtime_error("positive geometric dimensions required");
    }
    return cfg;
}

SurfaceEval evaluateAsphere(const Config& cfg, double r) {
    if (!std::isfinite(r) || r < 0.0) throw std::runtime_error("r must be finite and non-negative");
    const double c = 1.0 / cfg.R0;
    const double beta = (1.0 + cfg.K) * c * c;
    const double q = 1.0 - beta * r * r;
    if (!(q > 64.0 * std::numeric_limits<double>::epsilon()) || !std::isfinite(q)) {
        throw std::runtime_error("asphere outside finite-derivative conic domain");
    }
    const double sq = std::sqrt(q);
    double z = c * r * r / (1.0 + sq);
    double d1 = c * r / sq;
    double d2 = c / (q * sq);

    for (std::size_t i = 0; i < cfg.A.size(); ++i) {
        const int n = static_cast<int>(2 * (i + 1));
        const double a = cfg.A[i];
        if (a == 0.0) continue;
        z += a * std::pow(r, n);
        d1 += static_cast<double>(n) * a * std::pow(r, n - 1);
        d2 += static_cast<double>(n * (n - 1)) * a * std::pow(r, n - 2);
    }

    const double norm = std::sqrt(1.0 + d1 * d1);
    SurfaceEval e;
    e.radicand = q;
    e.sag = z;
    e.d1 = d1;
    e.d2 = d2;
    e.normal_r = -d1 / norm;
    e.normal_z = 1.0 / norm;
    e.kappa_meridional = d2 / (norm * norm * norm);
    e.kappa_circumferential = (r > 1e-14) ? d1 / (r * norm) : d2;
    ensureFinite(e.sag, "sag");
    ensureFinite(e.d1, "first derivative");
    ensureFinite(e.d2, "second derivative");
    return e;
}

double mathematicalDomainRadius(const Config& cfg) {
    const double onePlusK = 1.0 + cfg.K;
    if (!(onePlusK > 0.0)) return std::numeric_limits<double>::infinity();
    return cfg.R0 / std::sqrt(onePlusK);
}

ArcCandidate buildArcCandidate(const Config& cfg, double radius) {
    if (!(radius > 0.0) || !std::isfinite(radius)) throw std::runtime_error("arc radius must be positive finite");
    const double re = cfg.asphere_end_radius();
    const auto e = evaluateAsphere(cfg, re);
    const double nr = e.normal_r;
    const double nz = e.normal_z;

    ArcCandidate a;
    a.radius = radius;
    a.center_r = re - radius * nr;
    a.center_z = e.sag - radius * nz;
    a.start_angle_rad = std::atan2(e.sag - a.center_z, re - a.center_r);
    a.tangent_r = a.center_r;
    a.tangent_z = a.center_z + radius;
    a.platform_r = cfg.platform_start_radius();

    const double dx = a.platform_r - a.center_r;
    if (std::abs(dx) > radius) throw std::runtime_error("platform start lies outside candidate circular arc envelope");
    const double root = std::sqrt(std::max(0.0, radius * radius - dx * dx));
    a.platform_z = a.center_z + root;
    a.platform_slope = (root > 0.0) ? -dx / root : std::numeric_limits<double>::infinity();
    a.platform_tangent_angle_deg = std::atan(a.platform_slope) * 180.0 / kPi;
    a.radial_mismatch = a.tangent_r - a.platform_r;
    a.asphere_curvature = e.kappa_meridional;
    a.circle_curvature = 1.0 / radius;
    a.curvature_mismatch = a.asphere_curvature - a.circle_curvature;
    a.parameter_at_platform = arcParameterAtRadius(a, a.platform_r);
    return a;
}

Vec2 arcPoint(const ArcCandidate& arc, double t) {
    if (!std::isfinite(t) || t < -1e-12 || t > 1.0 + 1e-12) {
        throw std::runtime_error("arc parameter t must be in [0,1]");
    }
    const double angle = arc.start_angle_rad + (kPi * 0.5 - arc.start_angle_rad) * t;
    return {arc.center_r + arc.radius * std::cos(angle),
            arc.center_z + arc.radius * std::sin(angle)};
}

Vec2 arcPointAtRadius(const ArcCandidate& arc, double r) {
    const double dx = r - arc.center_r;
    if (std::abs(dx) > arc.radius) throw std::runtime_error("requested radius outside circle");
    const double dz = std::sqrt(std::max(0.0, arc.radius * arc.radius - dx * dx));
    return {r, arc.center_z + dz};
}

double arcParameterAtRadius(const ArcCandidate& arc, double r) {
    const double dx = r - arc.center_r;
    if (std::abs(dx) > arc.radius) throw std::runtime_error("requested radius outside circle");
    const double dz = std::sqrt(std::max(0.0, arc.radius * arc.radius - dx * dx));
    const double targetAngle = std::atan2(dz, dx);
    const double denom = kPi * 0.5 - arc.start_angle_rad;
    if (std::abs(denom) < 1e-14) return 0.0;
    return (targetAngle - arc.start_angle_rad) / denom;
}

double radiusRequiredForHorizontalPlatform(const Config& cfg) {
    const auto e = evaluateAsphere(cfg, cfg.asphere_end_radius());
    const double radialNormalMagnitude = -e.normal_r;
    if (!(radialNormalMagnitude > 0.0)) throw std::runtime_error("asphere tangent does not require outward transition");
    return (cfg.platform_start_radius() - cfg.asphere_end_radius()) / radialNormalMagnitude;
}

ToolCapCandidate buildSphericalCapCandidate(double sphere_radius, double chord_diameter) {
    if (!(sphere_radius > 0.0) || !(chord_diameter > 0.0) ||
        !std::isfinite(sphere_radius) || !std::isfinite(chord_diameter) ||
        chord_diameter > 2.0 * sphere_radius) {
        throw std::runtime_error("invalid spherical cap: chord diameter must be in (0, 2R]");
    }
    ToolCapCandidate c;
    c.sphere_radius = sphere_radius;
    c.chord_diameter = chord_diameter;
    c.base_radius = chord_diameter * 0.5;
    c.center_to_base_plane = std::sqrt(sphere_radius * sphere_radius - c.base_radius * c.base_radius);
    c.cap_sag = sphere_radius - c.center_to_base_plane;
    c.boundary_half_angle_deg = std::asin(c.base_radius / sphere_radius) * 180.0 / kPi;
    return c;
}

Vec3 sphericalCapPoint(const ToolCapCandidate& cap, double rho, double phi) {
    if (!std::isfinite(rho) || !std::isfinite(phi) || rho < 0.0 || rho > cap.base_radius + 1e-12) {
        throw std::runtime_error("spherical cap point outside radial domain");
    }
    return {rho * std::cos(phi), rho * std::sin(phi),
            std::sqrt(std::max(0.0, cap.sphere_radius * cap.sphere_radius - rho * rho))};
}

Vec3 sphericalCapNormal(const ToolCapCandidate& cap, double rho, double phi) {
    const Vec3 p = sphericalCapPoint(cap, rho, phi);
    return {p.x / cap.sphere_radius, p.y / cap.sphere_radius, p.z / cap.sphere_radius};
}

ContactCandidate buildApexContactCandidate(const Config& cfg, double r,
                                           double tool_radius,
                                           bool shared_numeric_unit_assumption) {
    if (!shared_numeric_unit_assumption) {
        throw std::runtime_error("contact offset requires explicit shared numeric length-unit assumption");
    }
    if (!(tool_radius > 0.0) || !std::isfinite(tool_radius)) throw std::runtime_error("tool radius must be positive finite");
    const auto e = evaluateAsphere(cfg, r);
    ContactCandidate c;
    c.workpiece_contact = {r, e.sag};
    c.tool_center = {r + tool_radius * e.normal_r, e.sag + tool_radius * e.normal_z};
    c.tool_axis = {-e.normal_r, -e.normal_z}; // local tool +Z aligned to the opposing contact normal
    c.tool_base_center = {c.tool_center.r + 0.0, c.tool_center.z + 0.0};
    // The base plane is offset from the sphere centre along the local tool +Z axis.
    const auto cap = buildSphericalCapCandidate(tool_radius, cfg.tool_outer_diameter);
    c.tool_base_center.r += cap.center_to_base_plane * c.tool_axis.r;
    c.tool_base_center.z += cap.center_to_base_plane * c.tool_axis.z;

    const Vec2 reconstructed{c.tool_center.r + tool_radius * c.tool_axis.r,
                             c.tool_center.z + tool_radius * c.tool_axis.z};
    c.contact_residual = std::hypot(reconstructed.r - r, reconstructed.z - e.sag);
    c.normal_dot = e.normal_r * c.tool_axis.r + e.normal_z * c.tool_axis.z;
    c.tool_axis_angle_deg = std::acos(std::clamp(c.tool_axis.z, -1.0, 1.0)) * 180.0 / kPi;
    return c;
}

void generateOutputs(const Config& cfg, const std::filesystem::path& output_dir,
                     bool candidate_contact_assume_shared_unit) {
    std::filesystem::create_directories(output_dir);
    const auto reports = output_dir.parent_path() / "reports";
    std::filesystem::create_directories(reports);

    const auto exactR2 = buildArcCandidate(cfg, cfg.workpiece_transition_radius);
    const double fittedR = radiusRequiredForHorizontalPlatform(cfg);
    const auto fittedRadius = buildArcCandidate(cfg, fittedR);
    const auto cap = buildSphericalCapCandidate(cfg.tool_R2, cfg.tool_outer_diameter);

    writeAsphereProfile(cfg, output_dir / "Workpiece_Asphere_Profile_R01.csv");
    writeAsphereSurface(cfg, output_dir / "Workpiece_Asphere_Surface_R01.csv");
    writeTransitionCandidates(cfg, output_dir / "Workpiece_Transition_Candidates_R01.csv", exactR2, fittedRadius);
    writePlatformCandidates(cfg, output_dir / "Workpiece_Platform_Candidates_R01.csv", exactR2, fittedRadius);
    writeCompositeProfiles(cfg, output_dir / "Workpiece_Profile_Candidate_Composite_R01.csv", exactR2, fittedRadius);
    writeToolCapProfile(cap, output_dir / "Tool_Spherical_Cap_Surface_R01.csv");
    writeContactCandidates(cfg, cap, output_dir / "Contact_Solution_Conditional_R01.csv",
                           candidate_contact_assume_shared_unit);
    writeStatus(cfg, cap, exactR2, fittedRadius, reports / "Geometry_Status_R01.json",
                candidate_contact_assume_shared_unit);

    auto summary = openOutput(reports / "R01_RUNTIME_SUMMARY.txt");
    summary << "PROJECT_CODE_A_R01\n"
            << "ASPHERE_STATUS=PASS_CONDITIONAL_MATHEMATICAL_MODEL\n"
            << "TRANSITION_STATUS=PARTIAL_CONDITIONAL_CANDIDATES_ONLY\n"
            << "WORKPIECE_CLOSED_SOLID=BLOCKED\n"
            << "TOOL_PHYSICAL_GEOMETRY=BLOCKED\n"
            << "CONTACT_EQUATIONS=PASS\n"
            << "CONTACT_CURVE="
            << (candidate_contact_assume_shared_unit ? "CONDITIONAL_SHARED_UNIT_ASSUMPTION" : "BLOCKED")
            << "\n"
            << "PRODUCTION_APPROVAL=NO-GO\n"
            << "exact_R2_tangent_radius=" << exactR2.tangent_r << "\n"
            << "platform_start_radius=" << exactR2.platform_r << "\n"
            << "exact_R2_radial_mismatch=" << exactR2.radial_mismatch << "\n"
            << "fitted_R_for_platform_tangency=" << fittedR << "\n"
            << "exact_R2_slope_at_platform_start=" << exactR2.platform_slope << "\n"
            << "exact_R2_tangent_angle_at_platform_start_deg=" << exactR2.platform_tangent_angle_deg << "\n"
            << "tool_cap_sag_candidate=" << cap.cap_sag << "\n"
            << "tool_cap_boundary_angle_deg=" << cap.boundary_half_angle_deg << "\n";
}

} // namespace r01
