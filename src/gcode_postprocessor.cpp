#include "gcode_postprocessor.hpp"
#include "panasonic_gm5_postprocessor.hpp"

#include <stdexcept>

namespace project_a {

const char* dialectName(ControllerDialect dialect) noexcept {
    switch (dialect) {
        case ControllerDialect::Gm5XzbCandidate: return "GM5_XZB_CANDIDATE";
        case ControllerDialect::CustomerSimGcodeR02: return "CUSTOMER_SIM_GCODE_R02";
        case ControllerDialect::CustomerSimGcodeV1: return "CUSTOMER_SIM_GCODE_V1";
        case ControllerDialect::PanasonicAGM5CHE032T: return "PANASONIC_AGM5CHE032T";
    }
    return "UNKNOWN";
}

std::string GCodePostProcessor::emit(ControllerDialect dialect, const Config& cfg,
                                     const Trajectory& tr, bool assumed_mm) {
    if (dialect == ControllerDialect::Gm5XzbCandidate) return generateXZBCandidate(cfg,tr,assumed_mm);
    if (dialect == ControllerDialect::CustomerSimGcodeR02) return generateR02Gcode(cfg, tr, assumed_mm);
    if (dialect == ControllerDialect::CustomerSimGcodeV1) return generateGcode(cfg, tr, assumed_mm);
    const auto gate = PanasonicGM5PostProcessor::generateNativeCn();
    throw std::runtime_error(std::string("postprocessor blocked for ") + dialectName(dialect) + ": " + gate.reason);
}

} // namespace project_a
