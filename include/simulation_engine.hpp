#pragma once
#include "project_a.hpp"
#include <cstddef>
#include <string>

namespace project_a {

struct SimulationSummary {
    bool playback_pass{false};
    std::size_t sample_count{};
    double duration_s{};
    double start_r{};
    double end_r{};
    double c_start_deg{};
    double c_end_deg{};
    double workpiece_rpm_min{};
    double workpiece_rpm_max{};
    double tool_rpm_min{};
    double tool_rpm_max{};
    std::string collision_status{"NOT_EVALUATED_TOOL_GEOMETRY_UNKNOWN"};
    std::string material_removal_status{"NOT_EVALUATED_NO_TIF_OR_PRESTON_MODEL"};
};

SimulationSummary runVirtualPlayback(const Config& cfg, const Trajectory& tr);
std::string simulationSummaryCsv(const SimulationSummary& summary);
std::string simulationSummaryMarkdown(const SimulationSummary& summary);

} // namespace project_a
