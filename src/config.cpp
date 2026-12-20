#include "project_a.hpp"
#include "coordinate_system.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <set>
#include <iomanip>
#include <locale>
#include <limits>
#include <regex>

namespace project_a {
namespace {
std::string trim(std::string value) {
    const auto first = std::find_if_not(value.begin(), value.end(), [](unsigned char c) { return std::isspace(c) != 0; });
    const auto last = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char c) { return std::isspace(c) != 0; }).base();
    if (first >= last) return {};
    return std::string(first, last);
}

double parseDouble(const std::string& key, const std::string& value) {
    // Locale-independent, decimal/scientific notation only (no hex, NaN or Inf).
    static const std::regex syntax(R"(^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$)");
    if (value.size()>128 || !std::regex_match(value,syntax)) throw std::runtime_error("invalid numeric config value for " + key + ": " + value);
    std::istringstream input(value); input.imbue(std::locale::classic()); double result=0;
    if (!(input>>result) || !input.eof()) throw std::runtime_error("numeric config parse failed: " + key+"="+value);
    const auto mantissa=value.substr(0,value.find_first_of("eE"));
    if (!std::isfinite(result) || (result==0 && mantissa.find_first_of("123456789")!=std::string::npos)) {
        throw std::runtime_error("invalid numeric config value for " + key + ": " + value);
    }
    return result;
}
}

Config loadConfig(const std::filesystem::path& path, std::filesystem::path* attempt) {
    if(!std::filesystem::is_regular_file(path) || std::filesystem::file_size(path)>65536) throw std::runtime_error("configuration must be a regular file <=65536 bytes");
    return loadConfigText(readTextFile(path),attempt);
}

Config loadConfigText(const std::string& text, std::filesystem::path* attempt) {
    if(text.size()>65536 || text.find('\0')!=std::string::npos) throw std::runtime_error("invalid configuration size or NUL");
    std::istringstream in(text);

    Config cfg;
    cfg.A.fill(0.0);
    std::unordered_map<std::string, std::string> values;
    std::string section;
    std::string line;
    std::size_t line_no = 0;
    std::set<std::string> sections;
    std::string duplicate;
    while (std::getline(in, line)) {
        ++line_no;
        line = trim(line);
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        if (line.front() == '[' && line.back() == ']') {
            section = trim(line.substr(1, line.size() - 2));
            if (section.empty() || !sections.insert(section).second) throw std::runtime_error("invalid or duplicate section: "+section);
            continue;
        }
        const auto eq = line.find('=');
        if (eq == std::string::npos) throw std::runtime_error("invalid config line " + std::to_string(line_no));
        const std::string key = trim(line.substr(0, eq));
        const std::string value = trim(line.substr(eq + 1));
        if(value.size()>512 || value.find_first_of("\r\n")!=std::string::npos) throw std::runtime_error("invalid config field length");
        if (key.empty() || value.empty()) throw std::runtime_error("empty config key/value at line " + std::to_string(line_no));
        const std::string full_key = section.empty() ? key : section + "." + key;
        if (!values.emplace(full_key, value).second) duplicate=full_key+"="+value;
    }

    if(attempt && values.count("project.config_schema_version") && values.count("output.output_directory"))
        *attempt=values.at("output.output_directory");
    if(!duplicate.empty())throw std::runtime_error("duplicate config key: "+duplicate);
    static const std::set<std::string> allowed={
        "kinematics.model", "kinematics.hypothesis", "kinematics.tool_hypothesis", "output.dialect",
        "identity.object_id",
        "identity.source_image",
        "identity.source_revision",
        "identity.approval_status",
        "identity.length_unit",
        "asphere.R0",
        "asphere.K",
        "asphere.A2",
        "asphere.A4",
        "asphere.A6",
        "asphere.A8",
        "asphere.A10",
        "asphere.A12",
        "asphere.A14",
        "asphere.A16",
        "asphere.A18",
        "asphere.A20",
        "workpiece_geometry.connection_radius",
        "workpiece_geometry.connection_radius_start_diameter",
        "workpiece_geometry.polish_diameter",
        "workpiece_geometry.platform_start_diameter",
        "workpiece_geometry.vertex_to_B_axis_center_distance",
        "workpiece_geometry.conditional_asphere_end_radius",
        "tool.outer_diameter",
        "tool.installation_angle_deg",
        "tool.contact_profile",
        "tool.effective_contact_radius",
        "tool.angle_reference",
        "tool.compensation",
        "spindles.workpiece_rpm",
        "spindles.tool_rpm",
        "spindles.speed_status",
        "virtual_motion.X_max_velocity",
        "virtual_motion.X_max_acceleration",
        "virtual_motion.Z_max_velocity",
        "virtual_motion.Z_max_acceleration",
        "virtual_motion.B_max_velocity",
        "virtual_motion.B_max_acceleration",
        "virtual_motion.C_speed_deg_s",
        "virtual_motion.sample_period_s",
        "virtual_motion.virtual_radial_acceleration_mm_s2",
        "virtual_motion.radial_acceleration_status",
        "virtual_motion.jerk_status",
        "virtual_motion.axis_mapping",
        "output.coordinate_decimals",
        "output.feed_decimals",
        "output.simulation_only",
        "output.production_approved",
        "output.allow_machine_export",
        "additional_customer_tool_and_machine_data.tool_shape_R2",
        "additional_customer_tool_and_machine_data.tool_workface_inclination_deg",
        "additional_customer_tool_and_machine_data.cantilever_distance_mm",
        "additional_customer_tool_and_machine_data.b_axis_actual_rotation_center_offset_um",
        "additional_customer_tool_and_machine_data.workpiece_axis_actual_rotation_center_offset_um",
        "additional_customer_tool_and_machine_data.controller_sync_compensation_ms",
        "additional_customer_tool_and_machine_data.removal_amount_um_per_time_unit",
        "additional_customer_tool_and_machine_data.additional_data_status",
        "toolpath.path_mode",
        "toolpath.direction",
        "toolpath.pass_count",
        "toolpath.geometry_scope",
        "toolpath.machining_diameter",
        "project.config_schema_version",
        "precision_targets.target_x_midpoint_error_mm",
        "precision_targets.target_z_midpoint_error_mm",
        "motion.virtual_feed_mm_s",
        "sampling.geometry_sample_count",
        "sampling.constraint_check_count",
        "numerical.velocity_search_max_iterations",
        "numerical.acceleration_safety_factor",
        "numerical.max_trajectory_segments",
        "output.output_directory",
        "output.line_number_start",
        "output.g56_line_number",
        "output.line_number_step"
    };
    for (const auto& entry:values) if (!allowed.count(entry.first)) throw std::runtime_error("unknown configuration key: "+entry.first+"="+entry.second);
    for (const auto& sec:sections) {
        bool known=false; for(const auto& key:allowed) if(key.rfind(sec+".",0)==0) {known=true;break;}
        if(!known) throw std::runtime_error("unknown configuration section: "+sec);
    }
    cfg.cfg01=values.count("project.config_schema_version")!=0;
    if(cfg.cfg01 && values.at("project.config_schema_version")!="1") throw std::runtime_error("unsupported CFG01 schema version");
    if(!cfg.cfg01) {
        for(const auto& entry:values) if(entry.first.rfind("project.",0)==0 || entry.first.rfind("motion.",0)==0 || entry.first.rfind("sampling.",0)==0 || entry.first.rfind("numerical.",0)==0 || entry.first.rfind("precision_targets.",0)==0 || entry.first=="output.output_directory" || entry.first.find("line_number")!=std::string::npos) throw std::runtime_error("CFG01 keys require schema version 1");
    }
    if(cfg.cfg01) {
        for(const auto& key:allowed) {
            if(key=="virtual_motion.C_speed_deg_s" || key=="kinematics.model" || key=="kinematics.hypothesis" || key=="kinematics.tool_hypothesis" || key=="output.dialect") continue; // derived, legacy assertion only
            if(!values.count(key)) throw std::runtime_error("missing required CFG01 key: "+key);
        }
    }
    cfg.input_fields.insert(values.begin(),values.end());
    cfg.source_sha256=sha256(text);
    cfg.source_config_text=text;
    auto integer=[&](const std::string& key,std::size_t fallback,std::size_t maximum)->std::size_t {
        const auto it=values.find(key); if(it==values.end()) {if(!cfg.cfg01) cfg.legacy_defaults[key]=std::to_string(fallback);return fallback;}
        if(it->second.empty() || it->second.find_first_not_of("0123456789")!=std::string::npos) throw std::runtime_error("invalid integer config value: "+key+"="+it->second);
        std::size_t pos=0; unsigned long long v;
        try{v=std::stoull(it->second,&pos);}catch(const std::out_of_range&){throw std::runtime_error("integer overflow: "+key+"="+it->second);}
        if(pos!=it->second.size() || v>maximum) throw std::runtime_error("integer config value outside range: "+key);
        return static_cast<std::size_t>(v);
    };

    auto get = [&](const std::string& key, const std::string& fallback) -> std::string {
        const auto it = values.find(key);
        if(it!=values.end()) return it->second;
        if(!cfg.cfg01) cfg.legacy_defaults[key]=fallback;
        return fallback;
    };
    auto number = [&](const std::string& key, double fallback) {
        const auto it = values.find(key);
        if(it!=values.end()) return parseDouble(key,it->second);
        if(!cfg.cfg01) {std::ostringstream repr;repr.imbue(std::locale::classic());repr<<std::setprecision(17)<<fallback;cfg.legacy_defaults[key]=repr.str();}
        return fallback;
    };

    const auto kin=get("kinematics.model","LEGACY_VIRTUAL");
    const auto hyp=get("kinematics.hypothesis","NONE");
    const auto cap=get("kinematics.tool_hypothesis","NONE");
    if(cap!="NONE" && cap!="HYPOTHETICAL_CAP_R2_OD_CHORD_FIXED_GAUGE") throw std::runtime_error("unknown tool hypothesis kinematics.tool_hypothesis="+cap);
    cfg.cap_gauge_sim=cap!="NONE";
    const auto dialect=get("output.dialect","CUSTOMER_SIM_GCODE_R02");
    if(kin!="LEGACY_VIRTUAL" && kin!="PARAMETRIC_KINEMATICS_SIM") throw std::runtime_error("unknown kinematics model kinematics.model="+kin);
    if(dialect!="CUSTOMER_SIM_GCODE_R02" && dialect!="GM5_XZB_CANDIDATE") throw std::runtime_error("unknown output dialect output.dialect="+dialect);
    cfg.parametric_b_sim=kin=="PARAMETRIC_KINEMATICS_SIM";
    cfg.xzb_candidate=dialect=="GM5_XZB_CANDIDATE";
    if((cfg.parametric_b_sim && hyp!="HYPOTHETICAL_B_WORKPIECE_LOCAL_POSITIVE_Z_POINT_TARGET") || (!cfg.parametric_b_sim && hyp!="NONE")) throw std::runtime_error("explicit hypothetical topology required; physical model BLOCKED");
    if((cfg.parametric_b_sim || cfg.xzb_candidate || cfg.cap_gauge_sim) && !cfg.cfg01) throw std::runtime_error("CFG02 candidate requires unified schema");
    const auto mode = get("toolpath.path_mode", "LEGACY_HALF_DIAMETER");
    if (mode == "FULL_DIAMETER") {
        cfg.path_mode = PathMode::FullDiameter;
        if (!values.count("toolpath.machining_diameter") || !values.count("workpiece_geometry.conditional_asphere_end_radius") || !values.count("workpiece_geometry.connection_radius_start_diameter")) throw std::runtime_error("explicit diameter and ASP boundary required");
        cfg.machining_diameter = number("toolpath.machining_diameter", 0.0);
        if (get("toolpath.geometry_scope", "") != "CONDITIONAL_ASP_ONLY" || get("toolpath.direction", "") != "LEFT_TO_RIGHT" || get("toolpath.pass_count", "") != "1") throw std::runtime_error("R02 requires explicit conditional ASP scope, LEFT_TO_RIGHT, pass_count=1");
    } else if (mode != "LEGACY_HALF_DIAMETER") throw std::runtime_error("unknown path mode");
    else if(values.count("toolpath.machining_diameter")) cfg.machining_diameter=number("toolpath.machining_diameter",0);
    cfg.object_id = get("identity.object_id", cfg.object_id);
    cfg.source_image = get("identity.source_image", cfg.source_image);
    cfg.length_unit = get("identity.length_unit", cfg.length_unit);
    cfg.R0 = number("asphere.R0", cfg.R0);
    cfg.K = number("asphere.K", cfg.K);
    for (int n = 2; n <= 20; n += 2) {
        const auto key = "asphere.A" + std::to_string(n);
        cfg.A[static_cast<std::size_t>(n / 2 - 1)] = number(key, 0.0);
    }
    cfg.connection_radius = number("workpiece_geometry.connection_radius", cfg.connection_radius);
    cfg.connection_radius_start_diameter = number("workpiece_geometry.connection_radius_start_diameter", cfg.connection_radius_start_diameter);
    cfg.polish_diameter = number("workpiece_geometry.polish_diameter", cfg.polish_diameter);
    cfg.platform_start_diameter = number("workpiece_geometry.platform_start_diameter", cfg.platform_start_diameter);
    cfg.vertex_to_B_axis_center_distance = number("workpiece_geometry.vertex_to_B_axis_center_distance", cfg.vertex_to_B_axis_center_distance);
    cfg.conditional_asphere_end_radius = number("workpiece_geometry.conditional_asphere_end_radius", cfg.conditional_asphere_end_radius);
    cfg.tool_outer_diameter = number("tool.outer_diameter", cfg.tool_outer_diameter);
    cfg.tool_installation_angle_deg = number("tool.installation_angle_deg", cfg.tool_installation_angle_deg);
    cfg.tool_shape_R2 = number("additional_customer_tool_and_machine_data.tool_shape_R2", cfg.tool_shape_R2);
    cfg.tool_workface_inclination_deg = number("additional_customer_tool_and_machine_data.tool_workface_inclination_deg", cfg.tool_workface_inclination_deg);
    cfg.cantilever_distance_mm = number("additional_customer_tool_and_machine_data.cantilever_distance_mm", cfg.cantilever_distance_mm);
    cfg.b_axis_actual_rotation_center_offset_um = number("additional_customer_tool_and_machine_data.b_axis_actual_rotation_center_offset_um", cfg.b_axis_actual_rotation_center_offset_um);
    cfg.workpiece_axis_actual_rotation_center_offset_um = number("additional_customer_tool_and_machine_data.workpiece_axis_actual_rotation_center_offset_um", cfg.workpiece_axis_actual_rotation_center_offset_um);
    cfg.controller_sync_compensation_ms = number("additional_customer_tool_and_machine_data.controller_sync_compensation_ms", cfg.controller_sync_compensation_ms);
    cfg.removal_amount_um_per_time_unit = number("additional_customer_tool_and_machine_data.removal_amount_um_per_time_unit", cfg.removal_amount_um_per_time_unit);
    cfg.workpiece_rpm = number("spindles.workpiece_rpm", cfg.workpiece_rpm);
    cfg.tool_rpm = number("spindles.tool_rpm", cfg.tool_rpm);
    cfg.x_max_velocity = number("virtual_motion.X_max_velocity", cfg.x_max_velocity);
    cfg.x_max_acceleration = number("virtual_motion.X_max_acceleration", cfg.x_max_acceleration);
    cfg.z_max_velocity = number("virtual_motion.Z_max_velocity", cfg.z_max_velocity);
    cfg.z_max_acceleration = number("virtual_motion.Z_max_acceleration", cfg.z_max_acceleration);
    cfg.b_max_velocity = number("virtual_motion.B_max_velocity", cfg.b_max_velocity);
    cfg.b_max_acceleration = number("virtual_motion.B_max_acceleration", cfg.b_max_acceleration);
    cfg.c_speed_deg_s = 6.0 * cfg.workpiece_rpm;
    if(values.count("virtual_motion.C_speed_deg_s") && std::abs(number("virtual_motion.C_speed_deg_s",0)-cfg.c_speed_deg_s)>1e-9)
        throw std::runtime_error("legacy C speed conflicts with derived 6 * workpiece rpm");
    cfg.sample_period_s = number("virtual_motion.sample_period_s", cfg.sample_period_s);
    cfg.virtual_radial_acceleration_mm_s2 = number("virtual_motion.virtual_radial_acceleration_mm_s2", cfg.virtual_radial_acceleration_mm_s2);
    cfg.coordinate_decimals = static_cast<int>(integer("output.coordinate_decimals",cfg.coordinate_decimals,12));
    cfg.feed_decimals = static_cast<int>(integer("output.feed_decimals",cfg.feed_decimals,15));
    if(values.count("motion.virtual_feed_mm_s")) cfg.virtual_feed_mm_s=number("motion.virtual_feed_mm_s",0.0);
    if(values.count("precision_targets.target_x_midpoint_error_mm") && values.at("precision_targets.target_x_midpoint_error_mm")!="UNSPECIFIED") cfg.target_x_midpoint_error_mm=number("precision_targets.target_x_midpoint_error_mm",0);
    if(values.count("precision_targets.target_z_midpoint_error_mm") && values.at("precision_targets.target_z_midpoint_error_mm")!="UNSPECIFIED") cfg.target_z_midpoint_error_mm=number("precision_targets.target_z_midpoint_error_mm",0);
    cfg.geometry_sample_count=integer("sampling.geometry_sample_count",501,1000001);
    cfg.constraint_check_count=integer("sampling.constraint_check_count",kDefaultConstraintCheckCount,10001);
    cfg.velocity_search_max_iterations=static_cast<int>(integer("numerical.velocity_search_max_iterations",kDefaultSearchIterations,160));
    cfg.acceleration_safety_factor=number("numerical.acceleration_safety_factor",kDefaultAccelerationSafetyFactor);
    cfg.max_trajectory_segments=integer("numerical.max_trajectory_segments",kMaxTrajectorySegments,kMaxTrajectorySegments);
    cfg.output_directory=get("output.output_directory","outputs");
    if(integer("output.line_number_start",kR02FirstLine,kR02FirstLine)!=kR02FirstLine || integer("output.g56_line_number",kR02DatumLine,kR02DatumLine)!=kR02DatumLine || integer("output.line_number_step",kR02LineStep,kR02LineStep)!=kR02LineStep) throw std::runtime_error("protected R02 line format");
    const std::map<std::string,std::string> protected_values={
        {"identity.approval_status","NOT_VERIFIED"},{"identity.length_unit","UNCONFIRMED"},
        {"identity.object_id","WORKPIECE_ASPHERE"},
        {"tool.contact_profile","UNKNOWN"},{"tool.effective_contact_radius","UNKNOWN"},{"tool.angle_reference","UNKNOWN"},{"tool.compensation","NOT_APPLIED"},
        {"spindles.speed_status","USER_AUTHORIZED_VIRTUAL"},{"virtual_motion.axis_mapping","VIRTUAL_ONLY"},
        {"virtual_motion.jerk_status","NOT_SUPPLIED"},{"virtual_motion.radial_acceleration_status","DEMONSTRATION_ASSUMPTION_NOT_CUSTOMER_DATA"},
        {"output.simulation_only","true"},{"output.production_approved","false"},{"output.allow_machine_export","false"},
        {"additional_customer_tool_and_machine_data.additional_data_status","REPORTED_NOT_INTERPRETED_NOT_USED_IN_TRAJECTORY"}};
    for(const auto& item:protected_values) if(values.count(item.first) && values.at(item.first)!=item.second) throw std::runtime_error("protected evidence or safety field: "+item.first+"="+values.at(item.first)+" expected "+item.second);
    if(cfg.cfg01 && !cfg.fullDiameter()) {
        if(get("toolpath.direction","")!="LEFT_TO_RIGHT" || get("toolpath.pass_count","")!="1" || get("toolpath.geometry_scope","")!="CONDITIONAL_ASP_ONLY") throw std::runtime_error("unsupported legacy mode options");
        if(cfg.machining_diameter!=0.0) throw std::runtime_error("legacy mode does not consume machining_diameter; use 0 and conditional radius instead");
    }
    try {
        validateConfig(cfg);
    } catch (const std::runtime_error& error) {
        const std::string why=error.what();
        std::string fields;
        auto show=[&](const std::string& prefix){
            for(const auto& item:cfg.input_fields)
                if(item.first.rfind(prefix,0)==0) fields+=" "+item.first+"="+item.second;
        };
        if(why.find("spindle")!=std::string::npos)show("spindles.");
        else if(why.find("numerical")!=std::string::npos){show("numerical.");show("sampling.");}
        else if(why.find("feed")!=std::string::npos)show("motion.");
        else if(why.find("output directory")!=std::string::npos)show("output.output_directory");
        else if(why.find("sample count")!=std::string::npos)show("sampling.");
        else if(why.find("target")!=std::string::npos)show("precision_targets.");
        else if(why.find("axis limit")!=std::string::npos)show("virtual_motion.");
        else {show("toolpath.");show("virtual_motion.");show("workpiece_geometry.");show("tool.");show("asphere.R0");}
        throw std::runtime_error(why+fields);
    }

    if (!(cfg.R0 > 0.0) || !(cfg.conditional_asphere_end_radius > 0.0) || !(cfg.sample_period_s > 0.0) || !(cfg.virtual_radial_acceleration_mm_s2 > 0.0)) {
        throw std::runtime_error("R0, conditional radius and sample period must be positive");
    }
    if (!(cfg.workpiece_rpm > 0.0) || !(cfg.tool_rpm > 0.0) || cfg.workpiece_rpm > 400.0 || cfg.workpiece_rpm < 100.0 || cfg.tool_rpm > 400.0 || cfg.tool_rpm < 100.0) {
        throw std::runtime_error("virtual spindle speeds must be within user-authorized 100..400 rpm range");
    }
    if (std::abs(cfg.c_speed_deg_s - 6.0 * cfg.workpiece_rpm) > 1e-9) {
        throw std::runtime_error("C speed must equal 6 * workpiece rpm in the virtual model");
    }
    if (cfg.coordinate_decimals < 6 || cfg.coordinate_decimals > 12 || cfg.feed_decimals < 6 || cfg.feed_decimals > 15) {
        throw std::runtime_error("coordinate/feed decimal precision outside supported range");
    }
    if (cfg.fullDiameter()) {
        for (const auto* key : {"identity.length_unit", "asphere.R0", "asphere.K"}) if (!values.count(key)) throw std::runtime_error("explicit geometry input missing");
        for (int n=2; n<=20; n+=2) if (!values.count("asphere.A"+std::to_string(n))) throw std::runtime_error("explicit asphere coefficient missing");
        if (get("output.simulation_only", "")!="true" || get("output.production_approved", "")!="false" || get("output.allow_machine_export", "")!="false") throw std::runtime_error("R02 requires explicit simulation-only flags");
        (void)pathRadius(cfg);
        if (cfg.coordinate_decimals != kR02CoordinateDecimals) throw std::runtime_error("R02 NC requires 9 coordinate decimals");
    }
    return cfg;
}

void validateConfig(const Config& cfg) {
    if((cfg.parametric_b_sim || cfg.xzb_candidate) && (!cfg.cfg01 || !cfg.fullDiameter())) throw std::runtime_error("CFG02 candidate requires full diameter unified config");
    if(cfg.parametric_b_sim && (!cfg.xzb_candidate || !std::isfinite(cfg.vertex_to_B_axis_center_distance) || cfg.vertex_to_B_axis_center_distance<0 || cfg.vertex_to_B_axis_center_distance>1000)) throw std::runtime_error("hypothetical B model requires XZB candidate and L in [0,1000] mm (simulation resource envelope, not machine limits)");
    if(cfg.cap_gauge_sim) {if(!cfg.parametric_b_sim) throw std::runtime_error("cap/gauge hypothesis requires B hypothesis");(void)hypotheticalCapGauge(cfg);}
    const double positive[]={cfg.R0,cfg.conditional_asphere_end_radius,cfg.connection_radius_start_diameter,cfg.connection_radius,cfg.polish_diameter,cfg.platform_start_diameter,cfg.tool_outer_diameter,cfg.x_max_velocity,cfg.x_max_acceleration,cfg.z_max_velocity,cfg.z_max_acceleration,cfg.b_max_velocity,cfg.b_max_acceleration,cfg.sample_period_s,cfg.virtual_radial_acceleration_mm_s2};
    for(double v:positive) if(!std::isfinite(v) || !(v>0)) throw std::runtime_error("nonpositive or nonfinite configuration quantity");
    if(cfg.x_max_velocity>250 || cfg.z_max_velocity>250 || cfg.b_max_velocity>120 || cfg.x_max_acceleration>1250 || cfg.z_max_acceleration>1250 || cfg.b_max_acceleration>600) throw std::runtime_error("virtual axis limit exceeds inherited envelope");
    if(!std::isfinite(cfg.K)) throw std::runtime_error("invalid K");
    for(double v:cfg.A) if(!std::isfinite(v)) throw std::runtime_error("invalid asphere coefficient");
    if(cfg.conditional_asphere_end_radius>kConditionalAspRadiusLimit || cfg.conditional_asphere_end_radius>cfg.connection_radius_start_diameter/2 || cfg.connection_radius_start_diameter>cfg.platform_start_diameter || cfg.platform_start_diameter>cfg.polish_diameter) throw std::runtime_error("BLOCKED: conditional ASP evidence boundary or geometry order");
    if(cfg.virtual_feed_mm_s && (!std::isfinite(*cfg.virtual_feed_mm_s) || !(*cfg.virtual_feed_mm_s>0))) throw std::runtime_error("virtual feed must be positive finite");
    for(const auto target:{cfg.target_x_midpoint_error_mm,cfg.target_z_midpoint_error_mm}) if(target && (!std::isfinite(*target) || !(*target>0))) throw std::runtime_error("midpoint target must be positive finite or UNSPECIFIED");
    if(!std::isfinite(cfg.workpiece_rpm)||!std::isfinite(cfg.tool_rpm)||cfg.workpiece_rpm<100||cfg.workpiece_rpm>400||cfg.tool_rpm<100||cfg.tool_rpm>400 || !std::isfinite(cfg.c_speed_deg_s) || std::abs(cfg.c_speed_deg_s-6*cfg.workpiece_rpm)>1e-9) throw std::runtime_error("virtual spindle constraints");
    if(cfg.geometry_sample_count<3 || cfg.geometry_sample_count>1000001 || (cfg.fullDiameter() && cfg.geometry_sample_count%2==0)) throw std::runtime_error("geometry sample count: 3..1000001, odd for full diameter");
    // Do not weaken the inherited finite sampling or search policy. Bounds are engineering resource limits, not continuous certificates.
    if(cfg.constraint_check_count<kDefaultConstraintCheckCount || cfg.constraint_check_count>10001 || (cfg.constraint_check_count-1)%(kDefaultConstraintCheckCount-1)!=0 || cfg.velocity_search_max_iterations<kDefaultSearchIterations || cfg.velocity_search_max_iterations>160 || !std::isfinite(cfg.acceleration_safety_factor) || !(cfg.acceleration_safety_factor>0) || cfg.acceleration_safety_factor>kDefaultAccelerationSafetyFactor || cfg.max_trajectory_segments<2 || cfg.max_trajectory_segments>kMaxTrajectorySegments) throw std::runtime_error("advanced numerical policy outside protected range");
    if(cfg.coordinate_decimals<6 || cfg.coordinate_decimals>12 || cfg.feed_decimals<6 || cfg.feed_decimals>15 || (cfg.fullDiameter() && cfg.coordinate_decimals!=kR02CoordinateDecimals)) throw std::runtime_error("unsupported NC format precision");
    if(cfg.cfg01 && (cfg.coordinate_decimals!=9 || cfg.feed_decimals!=12)) throw std::runtime_error("CFG01 preserves R02 fixed output precision; change requires format qualification");
    if(!std::regex_match(cfg.output_directory,std::regex("^(outputs|outputs_[A-Za-z0-9_-]{1,48})$"))) throw std::runtime_error("unsafe output directory: use outputs or outputs_NAME");
    const auto r=pathRadius(cfg);
    if(r>kConditionalAspRadiusLimit || r>=mathematicalDomainRadius(cfg)) throw std::runtime_error("BLOCKED: path outside evidence or finite-derivative conic domain");
    for(const auto x:{0.0,r}) {
        const auto v=evaluateAsphere(cfg,x);
        if(!std::isfinite(v.sag)||!std::isfinite(v.d1)||!std::isfinite(v.d2)||!std::isfinite(v.d3)) throw std::runtime_error("nonfinite geometry evaluation");
    }
}

std::string effectiveConfigText(const Config& cfg) {
    auto fields=cfg.input_fields;
    auto num=[&](const char* key,double value){std::ostringstream s;s.imbue(std::locale::classic());s<<std::setprecision(std::numeric_limits<double>::max_digits10)<<value;fields[key]=s.str();};
    if(cfg.virtual_feed_mm_s) num("motion.virtual_feed_mm_s",*cfg.virtual_feed_mm_s);
    num("virtual_motion.C_speed_deg_s",cfg.c_speed_deg_s);
    std::ostringstream s;s.imbue(std::locale::classic());s<<"# Effective configuration; simulation only. C_speed_deg_s is a derived consistency assertion.\n";
    std::string last;
    for(const auto& item:fields){const auto dot=item.first.find('.');const auto section=item.first.substr(0,dot);if(section!=last){s<<"\n["<<section<<"]\n";last=section;}s<<item.first.substr(dot+1)<<'='<<item.second<<'\n';}
    return s.str();
}

} // namespace project_a
