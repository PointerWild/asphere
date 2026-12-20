#include "project_a.hpp"

#include <cmath>
#include <cctype>
#include <vector>
#include <regex>
#include <cstdlib>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace project_a {
namespace {
std::string stripComments(const std::string& line) {
    const auto open = line.find('(');
    return line.substr(0, open);
}

double parseWordValue(const std::string& token, char letter) {
    if (token.size() < 2 || token[0] != letter) throw std::runtime_error("malformed G-code word: " + token);
    char* end = nullptr;
    const double value = std::strtod(token.c_str() + 1, &end);
    if (end == token.c_str() + 1 || *end != '\0' || !std::isfinite(value)) {
        throw std::runtime_error("invalid G-code numeric word: " + token);
    }
    return value;
}
}

static ParsedProgram parseLegacyGcode(const std::string& text) {
    if (text.find("OFFLINE_TEST_BEGIN") != std::string::npos || text.find("OFFLINE_TEST_END") != std::string::npos) {
        throw std::runtime_error("forbidden OFFLINE_TEST wrapper marker in CN file");
    }
    ParsedProgram program;
    program.simulation_only = text.find("STATUS: SIMULATION_ONLY") != std::string::npos;
    program.production_approved_false = text.find("PRODUCTION_APPROVED = FALSE") != std::string::npos;
    program.machine_export_false = text.find("ALLOW_MACHINE_EXPORT = FALSE") != std::string::npos;
    if (text.find("FORMAT: CUSTOMER_SIM_GCODE_V1") == std::string::npos ||
        text.find("AXIS_MAP: VIRTUAL_ONLY") == std::string::npos ||
        text.find("TOOL_COMPENSATION: NOT_APPLIED") == std::string::npos ||
        text.find("GM5_NATIVE: NOT_VERIFIED") == std::string::npos ||
        !program.simulation_only || !program.production_approved_false || !program.machine_export_false) {
        throw std::runtime_error("CN header safety/dialect metadata missing");
    }

    bool absolute = false;
    bool inverse_time = false;
    bool units_mm = false;
    bool ended = false;
    bool have_position = false;
    double x = 0.0, z = 0.0, b = 0.0, c = 0.0;
    double time = 0.0;
    double tool_rpm = 0.0;
    std::string line;
    std::istringstream input(text);
    while (std::getline(input, line)) {
        line = stripComments(line);
        std::istringstream words(line);
        std::string token;
        int g = -1, m = -1;
        std::unordered_map<char, double> values;
        while (words >> token) {
            if (token[0] == 'G') {
                const double code = parseWordValue(token, 'G');
                if (std::floor(code) != code) throw std::runtime_error("non-integer G-code");
                g = static_cast<int>(code);
            } else if (token[0] == 'M') {
                const double code = parseWordValue(token, 'M');
                if (std::floor(code) != code) throw std::runtime_error("non-integer M-code");
                m = static_cast<int>(code);
            } else {
                const char letter = token[0];
                if (letter != 'X' && letter != 'Z' && letter != 'B' && letter != 'C' && letter != 'F' && letter != 'S') {
                    throw std::runtime_error("unsupported word in CUSTOMER_SIM_GCODE_V1: " + token);
                }
                if (!values.emplace(letter, parseWordValue(token, letter)).second) {
                    throw std::runtime_error("duplicate G-code word: " + token);
                }
            }
        }
        if (g == -1 && m == -1 && values.empty()) continue;
        if (ended) throw std::runtime_error("content after M30 is not allowed");

        if (g == 21) { units_mm = true; program.saw_g21 = true; }
        else if (g == 90) { absolute = true; program.saw_g90 = true; }
        else if (g == 93) { inverse_time = true; program.saw_g93 = true; }
        else if (g == 0) {
            if (!units_mm || !absolute) throw std::runtime_error("G0 requires G21 and G90 in this dialect");
            if (!values.count('X') || !values.count('Z') || !values.count('B') || !values.count('C')) {
                throw std::runtime_error("initial G0 must specify X/Z/B/C");
            }
            x = values.at('X'); z = values.at('Z'); b = values.at('B'); c = values.at('C');
            have_position = true;
            program.samples.push_back({time, x, z, b, c, tool_rpm});
        } else if (g == 1) {
            if (!units_mm || !absolute || !inverse_time || !have_position) {
                throw std::runtime_error("G1 requires G21/G90/G93 and a prior G0 position");
            }
            for (char axis : {'X', 'Z', 'B', 'C'}) {
                if (!values.count(axis)) throw std::runtime_error("every G1 must specify X/Z/B/C");
            }
            if (!values.count('F') || !(values.at('F') > 0.0)) throw std::runtime_error("every G93 G1 requires positive F");
            if (!(tool_rpm > 0.0)) throw std::runtime_error("tool spindle must be running during G1 motion");
            const double dt = 60.0 / values.at('F');
            if (!(dt > 0.0) || !std::isfinite(dt)) throw std::runtime_error("invalid G93 inverse-time block duration");
            ParsedSegment seg;
            seg.start_time_s = time;
            seg.duration_s = dt;
            seg.x0 = x; seg.z0 = z; seg.b0_deg = b; seg.c0_deg = c;
            seg.x1 = values.at('X'); seg.z1 = values.at('Z'); seg.b1_deg = values.at('B'); seg.c1_deg = values.at('C');
            seg.feed_inverse_min = values.at('F');
            seg.tool_rpm = tool_rpm;
            program.segments.push_back(seg);
            time += dt;
            x = seg.x1; z = seg.z1; b = seg.b1_deg; c = seg.c1_deg;
            program.samples.push_back({time, x, z, b, c, tool_rpm});
        } else if (g != -1) {
            throw std::runtime_error("unsupported G-code command G" + std::to_string(g));
        }

        if (m == 3) {
            if (!values.count('S') || !(values.at('S') > 0.0)) throw std::runtime_error("M3 requires positive S tool spindle speed");
            tool_rpm = values.at('S');
            program.saw_m3 = true;
            if (program.samples.size() == 1) program.samples.back().tool_rpm = tool_rpm;
        } else if (m == 5) {
            tool_rpm = 0.0;
            program.saw_m5 = true;
        } else if (m == 30) {
            ended = true;
            program.saw_m30 = true;
        } else if (m != -1) {
            throw std::runtime_error("unsupported M-code M" + std::to_string(m));
        }
    }

    if (!(program.saw_g21 && program.saw_g90 && program.saw_g93 && program.saw_m3 && program.saw_m5 && program.saw_m30)) {
        throw std::runtime_error("required modal or spindle/end commands are missing");
    }
    if (program.segments.empty() || program.samples.size() != program.segments.size() + 1) {
        throw std::runtime_error("parsed program has no complete multi-axis motion sequence");
    }
    program.declared_tool_rpm = program.segments.front().tool_rpm;
    program.declared_workpiece_rpm = (program.segments.front().c1_deg - program.segments.front().c0_deg) /
                                     program.segments.front().duration_s / 6.0;
    return program;
}


ParsedProgram parseGcode(const std::string& text) {
    // R02 is deliberately a separate private numbered format; legacy V1 stays unchanged.
    if (text.find("CUSTOMER_SIM_GCODE_R02")==std::string::npos) return parseLegacyGcode(text);
    std::istringstream input(text);
    std::ostringstream legacy;
    std::string line;
    std::size_t index=0, motion_count=0;
    double datum_x=0,datum_z=0;
    bool initial=false, spindle=false, stop=false, end=false;
    const std::regex num("^[+-]?[0-9]+\\.[0-9]{"+std::to_string(kR02CoordinateDecimals)+"}$");
    const std::regex feed_num(R"(^[0-9]+\.[0-9]{6,15}$)");
    const std::vector<std::string> headers={
        "( FORMAT: CUSTOMER_SIM_GCODE_R02 )", "( STATUS: SIMULATION_ONLY )",
        "( AXIS_MAP: VIRTUAL_ONLY )", "( LENGTH_UNIT: MM_ASSUMPTION_FOR_SIMULATION_ONLY )",
        "( TOOL_COMPENSATION: NOT_APPLIED )", "( GM5_NATIVE: NOT_VERIFIED )",
        "( PRODUCTION_APPROVED = FALSE )", "( ALLOW_MACHINE_EXPORT = FALSE )",
        "( SCOPE: CONDITIONAL_ASP_ONLY; FULL_POLISH_PROFILE_BLOCKED )",
        "( INITIAL_STATE: VIRTUAL_PREPOSITIONED; G56_XZ_ONLY; G0_INITIAL_RECORD_NO_TRAVEL )",
        "( JERK_LIMIT: NOT_SUPPLIED; TRAPEZOIDAL_ACCELERATION_PROFILE )"};
    auto coordinate=[&](const std::string& tok,char axis){
        if(tok.empty() || tok[0]!=axis || !std::regex_match(tok.substr(1),num)) throw std::runtime_error("R02 invalid coordinate syntax");
        return parseWordValue(tok,axis);
    };
    while(std::getline(input,line)) {
        if (end || line.empty() || line.back()=='\r' || index>kMaxTrajectorySegments+30) throw std::runtime_error("R02 invalid line or trailing content");
        const auto space=line.find(' ');
        const auto expected=index==0?kR02FirstLine:index==1?kR02DatumLine:kR02LineStep*index;
        if(space==std::string::npos || line.substr(0,space)!="N"+std::to_string(expected)) throw std::runtime_error("R02 missing, duplicate or invalid line number");
        const std::string block=line.substr(space+1);
        std::istringstream words(block); std::vector<std::string> tokens;
        for(std::string t;words>>t;) tokens.push_back(t);
        if(index==0) {if(block!="G90") throw std::runtime_error("R02 G90 must be first");}
        else if(index==1) {
            if(tokens.size()!=3 || tokens[0]!="G56") throw std::runtime_error("R02 requires one G56 X Z datum after G90");
            datum_x=coordinate(tokens[1],'X');datum_z=coordinate(tokens[2],'Z');
            ++index;continue;
        } else if(index==2) {if(block!="G21") throw std::runtime_error("R02 G21 required");}
        else if(index==3) {if(block!="G93") throw std::runtime_error("R02 G93 required");}
        else if(index<4+headers.size()) {
            if(block!=headers[index-4]) throw std::runtime_error("R02 required metadata mismatch");
            if(index==4) {legacy << "( FORMAT: CUSTOMER_SIM_GCODE_V1 )\n"; ++index;continue;}
        } else if(!initial) {
            if(tokens.size()!=5 || tokens[0]!="G0") throw std::runtime_error("R02 initial pose record missing");
            if(coordinate(tokens[1],'X')!=datum_x || coordinate(tokens[2],'Z')!=datum_z) throw std::runtime_error("R02 datum/initial state mismatch");
            (void)coordinate(tokens[3],'B'); if(coordinate(tokens[4],'C')!=0.0) throw std::runtime_error("R02 initial C must be zero");
            initial=true;
        } else if(!spindle) {
            if(tokens.size()!=2 || tokens[0]!="M3" || !(parseWordValue(tokens[1],'S')>0.0)) throw std::runtime_error("R02 spindle record missing");
            spindle=true;
        } else if(!stop && !tokens.empty() && tokens[0]=="G1") {
            if(tokens.size()!=6) throw std::runtime_error("R02 G1 field count");
            for(std::size_t k=1;k<=4;++k) (void)coordinate(tokens[k]," XZBC"[k]);
            if(tokens[5][0]!='F' || !std::regex_match(tokens[5].substr(1),feed_num) || !(parseWordValue(tokens[5],'F')>0)) throw std::runtime_error("R02 invalid inverse time");
            ++motion_count;
        } else if(!stop && block=="M5" && motion_count>0) stop=true;
        else if(stop && block=="M30") end=true;
        else throw std::runtime_error("R02 unexpected command or order");
        legacy << block << '\n';++index;
    }
    if(!end || !initial || !spindle || !stop) throw std::runtime_error("R02 incomplete program");
    auto result=parseLegacyGcode(legacy.str());
    result.saw_g56=true;result.numbered_r02=true;result.datum_x=datum_x;result.datum_z=datum_z;
    if(!(result.samples.front().x<0 && result.samples.back().x>0) || std::abs(result.samples.front().x+result.samples.back().x)>1e-9)
        throw std::runtime_error("R02 signed diameter endpoints invalid");
    std::size_t centers=0;
    for(std::size_t i=0;i<result.samples.size();++i) {
        if(result.samples[i].x==0) ++centers;
        if(i && !(result.samples[i].x>result.samples[i-1].x)) throw std::runtime_error("R02 nonmonotone X");
    }
    if(centers!=1) throw std::runtime_error("R02 center must be unique");
    return result;
}

} // namespace project_a
