#pragma once
#include <string>

namespace project_a {

struct ToolGeometryStatus {
    double outer_diameter{};
    double installation_angle_deg{};
    bool contact_profile_verified{false};
    bool effective_contact_radius_verified{false};
    bool compensation_applied{false};
    std::string contact_profile_status{"UNKNOWN"};
    std::string angle_reference_status{"UNKNOWN"};

    bool mayApplyCompensation() const noexcept {
        return contact_profile_verified && effective_contact_radius_verified && angle_reference_status == "VERIFIED";
    }
};

} // namespace project_a
