#include "panasonic_gm5_postprocessor.hpp"

namespace project_a {

GM5PostResult PanasonicGM5PostProcessor::inspectReadiness() {
    return {false, "BLOCKED",
            "No verified physical X/Z/B/C mapping, site PLC/POU axis configuration, native C workpiece spindle "
            "semantics, B/C interpolation evidence, mixed-axis feed semantics, or validated site CN sample. "
            "The offline CUSTOMER_SIM_GCODE_V1 must not be relabelled as GM5 native CN."};
}

GM5PostResult PanasonicGM5PostProcessor::generateNativeCn() {
    return {false, "BLOCKED", "Fail-closed: native GM5 output is disabled until the required controller and machine evidence is verified."};
}

} // namespace project_a
