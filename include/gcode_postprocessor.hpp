#pragma once
#include "project_a.hpp"
#include <string>

namespace project_a {

enum class ControllerDialect {
    CustomerSimGcodeV1,
    CustomerSimGcodeR02,
    Gm5XzbCandidate,
    PanasonicAGM5CHE032T
};

const char* dialectName(ControllerDialect dialect) noexcept;

class GCodePostProcessor {
public:
    static std::string emit(ControllerDialect dialect, const Config& cfg,
                            const Trajectory& tr, bool assumed_mm);
};

} // namespace project_a
