#pragma once
#include <string>

namespace project_a {

struct GM5PostResult {
    bool generated{false};
    std::string status{"BLOCKED"};
    std::string reason;
};

class PanasonicGM5PostProcessor {
public:
    static GM5PostResult inspectReadiness();
    static GM5PostResult generateNativeCn();
};

} // namespace project_a
