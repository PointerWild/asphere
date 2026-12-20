#pragma once
#include "project_a.hpp"
#include <array>
#include <optional>
#include <string>
#include <utility>

namespace project_a {

struct Vec3 {
    double x{}, y{}, z{};
};

struct RigidTransform3 {
    std::array<double, 9> rotation{};
    Vec3 translation{};
};

struct WorkpieceCoordinateSystem {
    std::string name{"WORKPIECE_MATHEMATICAL_FRAME"};
    std::string status{"CONDITIONAL_MATHEMATICAL_FRAME"};
    Vec3 surfacePoint(const Config& cfg, double r, double phi_rad) const;
};

struct SurfaceCoordinateSystem {
    std::string name{"SURFACE_LOCAL_FRAME"};
    std::string normalConvention{"POSITIVE_LOCAL_Z_CANDIDATE_OUTWARD_SIDE_UNVERIFIED"};
    Vec3 positiveLocalZNormal(const Config& cfg, double r, double phi_rad) const;
};

struct ToolCoordinateSystem {
    std::string name{"TOOL_FRAME"};
    std::string status{"SYMBOLIC_ONLY_CONTACT_GEOMETRY_BLOCKED"};
    bool physicalPoseAvailable{false};
};

// Axis path derivatives with respect to signed meridian u (not machine X).
struct AxisPathGeometry { double x{},z{},x1{1},x2{},z1{},z2{},b_deg{},b1_deg{},b2_deg{}; };
struct CapGaugeHypothesis { double radius{},base_distance{},half_angle_deg{},axis_x{},axis_z{},gauge_offset_x{},gauge_offset_z{}; };
CapGaugeHypothesis hypotheticalCapGauge(const Config&);
AxisPathGeometry hypotheticalBGeometry(const Config&,double);

struct VirtualMachineCoordinateSystem {
    std::string name{"VIRTUAL_MACHINE_FRAME"};
    std::string status{"VIRTUAL_ONLY_PHYSICAL_AXIS_MAPPING_BLOCKED"};
    // Legacy: radial r >= 0. R02: signed meridian coordinate in [-D/2,D/2].
    Sample mapReferencePoint(const Config& cfg, double path_coordinate, double time_s) const;
};

class CoordinateTransformation {
public:
    explicit CoordinateTransformation(std::optional<RigidTransform3> transform = std::nullopt)
        : transform_(std::move(transform)) {}
    bool available() const noexcept { return transform_.has_value(); }
    Vec3 apply(const Vec3& point) const;
private:
    std::optional<RigidTransform3> transform_;
};

} // namespace project_a
