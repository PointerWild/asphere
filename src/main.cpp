#include "publication.hpp"
#include <map>
#include "project_a.hpp"
#include "panasonic_gm5_postprocessor.hpp"
#include "gcode_postprocessor.hpp"
#include "simulation_engine.hpp"

#include <filesystem>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <regex>
#include <iostream>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;
using namespace project_a;

namespace {
struct Args {
    std::string command;
    fs::path config{"config/customer.ini"};
    fs::path run_dir;
    bool feed_override{false};
    bool assume_mm{false};
    double feed{0.0};
};

void printUsage() {
    std::cout << "Project Code A — offline aspheric CNC toolpath and CN generator\n"
              << "Usage:\n"
              << "  project_code_a --validate-config | --show-config [--config FILE]\n"
              << "  project_code_a --geometry [--config FILE]\n"
              << "  project_code_a --generate --assume-mm-for-simulation [--virtual-feed-mm-s VALUE] [--config FILE]\n"
              << "  project_code_a --verify --assume-mm-for-simulation [--virtual-feed-mm-s VALUE] [--config FILE] [--run-dir DIR]\n"
              << "  project_code_a --all --assume-mm-for-simulation [--virtual-feed-mm-s VALUE] [--config FILE]\n";
}

Args parseArgs(int argc, char** argv) {
    Args a;
    bool explicitConfig=false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") { a.command = "help"; return a; }
        if (arg == "--geometry" || arg == "--generate" || arg == "--verify" || arg == "--all" || arg == "--validate-config" || arg == "--show-config") {
            if (!a.command.empty()) throw std::runtime_error("select exactly one command");
            a.command = arg;
        } else if (arg == "--assume-mm-for-simulation") {
            a.assume_mm = true;
        } else if (arg == "--virtual-feed-mm-s") {
            if (++i >= argc) throw std::runtime_error("missing value after --virtual-feed-mm-s");
            if(a.feed_override) throw std::runtime_error("duplicate feed override");
            std::string value=argv[i]; std::size_t used=0;
            if(value.size()>128 || !std::regex_match(value,std::regex(R"(^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$)"))) throw std::runtime_error("invalid CLI feed syntax");
            a.feed = std::stod(value,&used);
            if(used!=value.size() || !std::isfinite(a.feed) || !(a.feed>0)) throw std::runtime_error("invalid CLI feed");
            a.feed_override=true;
        } else if (arg == "--run-dir") {
            if(++i>=argc || !a.run_dir.empty()) throw std::runtime_error("invalid run-dir");
            a.run_dir=argv[i];
        } else if (arg == "--config") {
            if (++i >= argc) throw std::runtime_error("missing value after --config");
            if(explicitConfig) throw std::runtime_error("duplicate --config");
            explicitConfig=true;
            a.config = argv[i];
        } else {
            throw std::runtime_error("unknown argument: " + arg);
        }
    }
    if (a.command.empty()) throw std::runtime_error("no command selected");
    return a;
}

fs::path ncPath(const Config& cfg) {
    if(cfg.xzb_candidate) return "outputs/CUSTOMER_VSIM_001_XZB_CANDIDATE_SIM_ONLY.nc";
    return cfg.fullDiameter() ? "outputs/CUSTOMER_VSIM_001_R02_FULL_DIAMETER_SIM_ONLY.nc" : "outputs/CUSTOMER_VSIM_001_SIM_ONLY.cn";
}

void runGeometry(const Config& cfg) {
    writeGeometryCsv(cfg, cfg.fullDiameter() ? "outputs/Full_Diameter_Workpiece_Profile.csv" : "outputs/Workpiece_Asphere_Profile.csv", cfg.geometry_sample_count);
    if(cfg.cfg01) writeProfileCandidates(cfg);
    std::cout << "GEOMETRY_ONLY profile samples=" << cfg.geometry_sample_count << " conditional_r_end=" << cfg.conditional_asphere_end_radius
              << " mathematical_domain_radius=" << mathematicalDomainRadius(cfg)
              << " length_unit=" << cfg.length_unit << '\n';
}

void enforceCfg01MidpointPolicy(const Config& cfg,const Verification& v) {
    if(!cfg.cfg01) return; // historical R02 CLI verification behavior is unchanged
    const double x=v.midpoint_x_chord_error.max_abs,z=v.midpoint_z_chord_error.max_abs,b=v.midpoint_b_chord_error.max_abs,c=v.midpoint_c_chord_error.max_abs;
    std::cout<<std::setprecision(17)<<"MIDPOINT_METRICS X_mm="<<x<<" Z_mm="<<z<<" B_deg="<<b<<" C_deg="<<c<<'\n';
    if(!std::isfinite(x)||!std::isfinite(z)||!std::isfinite(b)||!std::isfinite(c)|| !(z<kInheritedMidpointZLimitMm) || !(b<kInheritedMidpointBLimitDeg))
        throw std::runtime_error("CFG01 inherited midpoint fixture limits exceeded; no NC published (Z<1e-5 mm, B<1e-3 deg)");
    if((cfg.target_x_midpoint_error_mm && x>*cfg.target_x_midpoint_error_mm) || (cfg.target_z_midpoint_error_mm && z>*cfg.target_z_midpoint_error_mm))
        throw std::runtime_error("CFG01 explicit user midpoint target not met; no NC published");
}

Verification runGenerateAndVerify(const Config& cfg, const Args& args) {
    if (!args.assume_mm) throw std::runtime_error("--generate/--verify requires --assume-mm-for-simulation because source length unit is unconfirmed");
    if (!(args.feed > 0.0)) throw std::runtime_error("--generate/--verify requires a configured or explicit positive virtual feed");
    const auto tr = generateTrajectory(cfg, args.feed);
    const double peak=tr.samples[tr.samples.size()/2].radial_velocity;
    std::cout<<std::setprecision(17)<<"ACTUAL_PERIOD_S="<<tr.sample_period_s<<"\nPEAK_FEED_MM_S="<<peak<<'\n';
    if(cfg.fullDiameter()){
        std::cout<<std::fixed<<std::setprecision(9)<<"G56_START=X"<<tr.samples.front().x<<" Z"<<tr.samples.front().z;
        if(cfg.xzb_candidate) std::cout<<" B"<<tr.samples.front().b_deg;
        std::cout<<std::defaultfloat<<std::setprecision(17)<<'\n';
    }
    std::ostringstream diagnostics;
    diagnostics.imbue(std::locale::classic());
    diagnostics<<std::setprecision(17)<<"\n  \"peak_feed_mm_s\": "<<peak
        <<",\n  \"vertex_to_B_mm\": "<<cfg.vertex_to_B_axis_center_distance
        <<",\n  \"B_distance_applied\": "<<(cfg.parametric_b_sim?"true":"false")<<",";
    writeTrajectoryCsv(tr, cfg.fullDiameter() ? "outputs/Full_Diameter_Axis_Trajectory.csv" : "outputs/Virtual_MultiAxis_Trajectory.csv");
    writeDynamicsCsv(tr, cfg.fullDiameter() ? "outputs/Full_Diameter_Motion_Trajectory.csv" : "outputs/Virtual_Axis_Dynamics.csv");
    if (cfg.fullDiameter()) writeContactCandidateCsv(cfg,tr,"outputs/Full_Diameter_Contact_Path.csv");
    const auto sim = runVirtualPlayback(cfg, tr);
    writeTextFile("outputs/Simulation_Results.csv", simulationSummaryCsv(sim));
    writeTextFile("reports/Virtual_Playback_Report.md", simulationSummaryMarkdown(sim));
    const auto gm5 = PanasonicGM5PostProcessor::inspectReadiness();
    writeTextFile("reports/GM5_Postprocessor_Status.md", "# Panasonic GM5 Postprocessor Status\n\n**" + gm5.status + "**\n\n" + gm5.reason + "\n");
    if (!sim.playback_pass) throw std::runtime_error("virtual playback validation failed");
    if(cfg.xzb_candidate) {
        const auto text=GCodePostProcessor::emit(ControllerDialect::Gm5XzbCandidate,cfg,tr,args.assume_mm);
        const auto v=verifyXZBCandidate(cfg,tr,text);
        if(!v.pass) throw std::runtime_error("XZB candidate verification failed: "+v.detail);
        enforceCfg01MidpointPolicy(cfg,v);
        writeRunEvidence(cfg,tr,v,text);
        writeTextFile("outputs/Parameter_Scope.txt", std::string("SIMULATION_ONLY; ")+(cfg.parametric_b_sim?"B distance active in explicit hypothetical topology only.":"LEGACY_VIRTUAL: B distance NOT APPLIED.")+(cfg.cap_gauge_sim?"\nHypothetical cap/gauge geometry active; no physical contact approval.":"\nCantilever and tool dimensions not applied.")+"\nBLOCKED: actual effective tool contact, workface inclination, 5 um offsets, sync compensation, removal, R2/platform and physical topology.\nNo actual machine or GM5 compatibility.\n");
        writeTextFile(ncPath(cfg),text);
        if(readTextFile(ncPath(cfg))!=text)throw std::runtime_error("XZB readback mismatch");
        const auto effective=effectiveConfigText(cfg);
        writeTextFile("outputs/Effective_Config.ini",effective);
        writeTextFile("outputs/Input_Config.ini",cfg.source_config_text);
        std::ostringstream d;d.imbue(std::locale::classic());d<<std::setprecision(17)<<"parameter,value,unit\npath_radius,"<<pathRadius(cfg)<<",mm_assumption\nrequested_feed,"<<args.feed<<",mm/s\nfeasible_feed_limit,"<<tr.radial_feed_limit_mm_s<<",mm/s\nactual_acceleration,"<<tr.radial_acceleration_mm_s2<<",mm/s2\nactual_sample_period,"<<tr.sample_period_s<<",s\nduration,"<<tr.duration_s<<",s\nnode_count,"<<tr.samples.size()<<",count\nmidpoint_x_error,"<<v.midpoint_x_chord_error.max_abs<<",mm\nmidpoint_z_error,"<<v.midpoint_z_chord_error.max_abs<<",mm\nmidpoint_b_error,"<<v.midpoint_b_chord_error.max_abs<<",deg\n";
        d<<"peak_feed,"<<peak<<",mm/s\nrequested_sample_period,"<<cfg.sample_period_s<<",s\nsegment_count,"<<tr.samples.size()-1<<",count\nconstraint_points_per_scan,"<<tr.constraint_points_per_scan<<",count\nvelocity_search_iterations_executed,"<<tr.velocity_search_iterations_executed<<",count\nC_speed,"<<cfg.c_speed_deg_s<<",deg/s\nworkpiece_phase,"<<tr.samples.back().c_deg<<",deg\ntool_phase_diagnostic,"<<6*cfg.tool_rpm*tr.duration_s<<",deg\n";
        writeTextFile("outputs/Derived_Parameters.csv",d.str());
        std::ostringstream j;j.imbue(std::locale::classic());j<<std::setprecision(17)<<"{\n  \"software_version\": \"R02-CFG03\",\n  \"original_config_sha256\": \""<<cfg.source_sha256<<"\",\n  \"effective_config_sha256\": \""<<sha256(effective)<<"\",\n  \"nc_sha256\": \""<<sha256(text)<<"\",\n  \"duration_s\": "<<tr.duration_s<<",\n  \"nodes\": "<<tr.samples.size()<<",\n  \"verification\": \"PASS_CONDITIONAL_XZB_CANDIDATE\",\n  \"kinematics\": \""<<(cfg.cap_gauge_sim?"HYPOTHETICAL_B_CAP_GAUGE":cfg.parametric_b_sim?"HYPOTHETICAL_B_POINT_TARGET":"LEGACY_VIRTUAL")<<"\",\n  \"PHYSICAL_MACHINE_STATUS\": \"BLOCKED\",\n  \"GM5_NATIVE_COMPATIBILITY_STATUS\": \"BLOCKED\",\n  \"PRODUCTION_APPROVAL\": \"NO-GO\",\n  \"EXPORT_SCOPE\": \"SIMULATION_ONLY\"\n}\n";
        std::ostringstream more;
        more.imbue(std::locale::classic());
        more<<std::setprecision(17)<<", \"nc_file\": \""<<ncPath(cfg).filename().string()<<"\",\n"
            <<"  \"cli_feed_override\": "<<(args.feed_override?"true":"false")<<",\n"
            <<"  \"requested_feed_mm_s\": "<<args.feed<<",\n"
            <<"  \"feasible_feed_limit_mm_s\": "<<tr.radial_feed_limit_mm_s<<",\n"
            <<"  \"actual_acceleration_mm_s2\": "<<tr.radial_acceleration_mm_s2<<",\n"
            <<"  \"requested_sample_period_s\": "<<cfg.sample_period_s<<",\n"
            <<"  \"actual_sample_period_s\": "<<tr.sample_period_s<<",\n"
            <<"  \"start_x\": "<<tr.samples.front().x<<", \"end_x\": "<<tr.samples.back().x<<",\n"
            <<"  \"inherited_midpoint_fixture\": \"PASS\", \"timing\": \"XZ_CHORD_CANDIDATE_ONLY\"\n";
        auto manifest=j.str();manifest.insert(manifest.rfind('}'),more.str());
        manifest.insert(1,diagnostics.str());
        writeTextFile("outputs/Run_Manifest.json",manifest);
        writeTextFile("reports/XZB_CANDIDATE_VALIDATION.md", "# Candidate only\n"+v.detail+"\nNominal time and sampled midpoint checks only; physical contact, actual controller timing and collision BLOCKED.\n");
        std::cout<<"TRAJECTORY samples="<<tr.samples.size()<<" duration_s="<<tr.duration_s<<" XZB_CANDIDATE=PASS\n";
        return v;
    }
    const auto gcode = GCodePostProcessor::emit(cfg.fullDiameter() ? ControllerDialect::CustomerSimGcodeR02 : ControllerDialect::CustomerSimGcodeV1, cfg, tr, args.assume_mm);
    // Validate before publishing. R02 uses a separate output filename; legacy input is never overwritten by R02.
    const auto pre = verifyGcode(cfg,tr,gcode,parseGcode(gcode));
    if (!pre.pass) throw std::runtime_error("offline NC prepublication verification failed");
    enforceCfg01MidpointPolicy(cfg,pre);
    writeTextFile(ncPath(cfg), gcode);
    const auto written = readTextFile(ncPath(cfg));
    const auto parsed = parseGcode(written);
    const auto verification = verifyGcode(cfg, tr, written, parsed);
    writeVerificationReport(cfg, tr, verification, "reports/GCode_Validation_Report.md", args.assume_mm);
    writeAcceptanceReport(cfg, "reports/PROJECT_CODE_A_ACCEPTANCE_REPORT.md", &verification, args.feed, args.assume_mm);
    std::cout << "TRAJECTORY samples=" << tr.samples.size() << " duration_s=" << tr.duration_s
              << " radial_feed_mm_s=" << tr.radial_feed_limit_mm_s
              << " radial_accel_mm_s2=" << tr.radial_acceleration_mm_s2 << '\n';
    std::cout << "GCODE bytes=" << written.size() << " parsed_segments=" << parsed.segments.size()
              << " workpiece_rpm=" << parsed.declared_workpiece_rpm
              << " tool_rpm=" << parsed.declared_tool_rpm << '\n';
    std::cout << "ROUNDTRIP=" << (verification.pass ? "PASS" : "FAIL") << " " << verification.detail << '\n';
    if (!verification.pass) throw std::runtime_error("offline G-code validation failed; see reports/GCode_Validation_Report.md");
    if(cfg.cfg01) {
        enforceCfg01MidpointPolicy(cfg,verification);
        writeRunEvidence(cfg,tr,verification,written);
        const auto effective=effectiveConfigText(cfg);
        writeTextFile("outputs/Effective_Config.ini",effective);
        writeTextFile("outputs/Input_Config.ini",cfg.source_config_text);
        std::ostringstream d;d.imbue(std::locale::classic());d<<std::setprecision(17);
        d<<"parameter,value,unit\npath_radius,"<<pathRadius(cfg)<<",mm_assumption\nrequested_feed,"<<args.feed<<",mm/s\nfeasible_feed_limit,"<<tr.radial_feed_limit_mm_s<<",mm/s\npeak_feed,"<<tr.samples[tr.samples.size()/2].radial_velocity<<",mm/s\nactual_acceleration,"<<tr.radial_acceleration_mm_s2<<",mm/s2\nrequested_sample_period,"<<cfg.sample_period_s<<",s\nactual_sample_period,"<<tr.sample_period_s<<",s\nnode_count,"<<tr.samples.size()<<",count\nsegment_count,"<<tr.samples.size()-1<<",count\nconstraint_points_per_scan,"<<tr.constraint_points_per_scan<<",count\nvelocity_search_iterations_executed,"<<tr.velocity_search_iterations_executed<<",count\nduration,"<<tr.duration_s<<",s\nC_speed,"<<cfg.c_speed_deg_s<<",deg/s\nworkpiece_phase,"<<tr.samples.back().c_deg<<",deg\ntool_phase_diagnostic,"<<6*cfg.tool_rpm*tr.duration_s<<",deg\n";
        d<<"midpoint_x_error,"<<verification.midpoint_x_chord_error.max_abs<<",mm\nmidpoint_z_error,"<<verification.midpoint_z_chord_error.max_abs<<",mm\nmidpoint_b_error,"<<verification.midpoint_b_chord_error.max_abs<<",deg\nmidpoint_c_error,"<<verification.midpoint_c_chord_error.max_abs<<",deg\n";
        writeTextFile("outputs/Derived_Parameters.csv",d.str());
        std::ostringstream j;j.imbue(std::locale::classic());j<<std::setprecision(17);
        j<<"{\n  \"software_version\": \"R02-CFG03\",\n  \"original_config_sha256\": \""<<cfg.source_sha256<<"\",\n  \"effective_config_sha256\": \""<<sha256(effective)<<"\",\n  \"cli_feed_override\": "<<(args.feed_override?"true":"false")<<",\n  \"requested_feed_mm_s\": "<<args.feed<<",\n  \"feasible_feed_limit_mm_s\": "<<tr.radial_feed_limit_mm_s<<",\n  \"actual_acceleration_mm_s2\": "<<tr.radial_acceleration_mm_s2<<",\n  \"requested_sample_period_s\": "<<cfg.sample_period_s<<",\n  \"actual_sample_period_s\": "<<tr.sample_period_s<<",\n  \"duration_s\": "<<tr.duration_s<<",\n  \"nodes\": "<<tr.samples.size()<<",\n  \"start_x\": "<<tr.samples.front().x<<",\n  \"end_x\": "<<tr.samples.back().x<<",\n  \"nc_file\": \""<<ncPath(cfg).filename().string()<<"\",\n  \"nc_sha256\": \""<<sha256(written)<<"\",\n  \"verification\": \"PASS_CONDITIONAL_OFFLINE\",\n  \"PHYSICAL_MACHINE_STATUS\": \"BLOCKED\",\n  \"GM5_NATIVE_COMPATIBILITY_STATUS\": \"BLOCKED\",\n  \"PRODUCTION_APPROVAL\": \"NO-GO\",\n  \"EXPORT_SCOPE\": \"SIMULATION_ONLY\"\n}\n";
        // The manifest separately records midpoint diagnostics, not a continuous-interval or physical certificate.
        auto manifest=j.str();
        manifest.insert(manifest.rfind('}'), "  ,\"inherited_midpoint_fixture\": \"PASS\",\n  \"midpoint_metrics_scope\": \"SAMPLED_LINEAR_INTERPOLATION_ONLY\"\n");
        manifest.insert(1,diagnostics.str());
        writeTextFile("outputs/Run_Manifest.json",manifest);
        // Report which inputs are not active physical model parameters, regardless of their numerical values.
        writeTextFile("outputs/Parameter_Scope.txt","SIMULATION_ONLY; source units unconfirmed; X/Z/B/C virtual mapping.\nTool geometry, offsets, removal parameters, connection/platform geometry are REPORTED_NOT_APPLIED.\nOnly conditional ASP; physical tool contact and full polish diameter BLOCKED.\nNo real machining/GM5 permission.\n");
    }
    return verification;
}

fs::path selected(const fs::path& request){
    std::cerr<<"CONFIG_REQUEST="<<fs::absolute(request).string()<<'\n';
    static const std::map<std::string,std::string> moves={
        {"config/customer_b_hypothesis.ini","config/examples/b_axis.ini"},
        {"config/customer_cap_hypothesis.ini","config/examples/tool_cap.ini"},
        {"config/customer_cfg01_frozen.ini","config/legacy/customer_cfg01_frozen.ini"},
        {"config/customer_part_a.ini","config/legacy/customer_part_a.ini"},
        {"config/customer_r02.ini","config/legacy/customer_r02.ini"},
        {"config/customer_r02_polish_requested.ini","config/legacy/customer_r02_polish_requested.ini"}};
    auto mapped=moves.find(request.string());
    if(fs::symlink_status(request).type()==fs::file_type::not_found && mapped!=moves.end()){
        std::cerr<<"MIGRATED_CONFIG_WARNING="<<mapped->second<<" (explicit historic selection)\n";
        return mapped->second;
    }
    return request;
}
}

int main(int argc, char** argv) {
    Args args;
    fs::path attempt;
    try {
        args = parseArgs(argc, argv);
        if (args.command == "help") { printUsage(); return 0; }
        args.config=selected(args.config);
        std::cerr<<"CONFIG_FILE="<<fs::absolute(args.config).string()<<'\n';
        Config loaded=loadConfig(args.config,&attempt);
        if(!loaded.cfg01) {
            std::cerr<<"LEGACY_COMPATIBILITY: use an isolated working directory; legacy output paths are unchanged.\n";
            for(const auto& item:loaded.legacy_defaults) std::cerr<<"LEGACY_DEFAULT: "<<item.first<<'='<<item.second<<'\n';
            if(!args.run_dir.empty()) throw std::runtime_error("--run-dir is only for CFG01 verify");
        }
        if(args.feed_override) {
            if(loaded.cfg01) std::cerr<<"CFG01: explicit CLI feed overrides config value\n";
            loaded.virtual_feed_mm_s=args.feed;
        } else if(loaded.virtual_feed_mm_s) args.feed=*loaded.virtual_feed_mm_s;
        validateConfig(loaded);
        const Config cfg=std::move(loaded);
        if(!args.run_dir.empty() && args.command!="--verify") throw std::runtime_error("run-dir is only for verify");
        if(args.command=="--validate-config" || args.command=="--show-config") {
            if(args.command=="--show-config") std::cout<<effectiveConfigText(cfg);
            else std::cout<<"CONFIG_VALID: parameter/schema/domain checks only; trajectory feasibility not yet evaluated\n";
            return 0;
        }
        if(cfg.cfg01 && (args.command=="--geometry" || args.command=="--generate" || args.command=="--all")) {
            if(args.command!="--geometry" && (!args.assume_mm || !(args.feed>0))) throw std::runtime_error("explicit mm assumption and positive feed required");
            std::cerr<<"CFG03: conditional ASP only; real mechanical compensation, transition/platform, center-error and process evidence NOT APPLIED. No physical or GM5 approval.\n";
            if(cfg.parametric_b_sim) std::cerr<<"HYPOTHETICAL_SIMULATION: B on workpiece; local +Z offset L, relative X/Z, no physical tool contact.\n";
            if(cfg.cap_gauge_sim) std::cerr<<"HYPOTHETICAL_CAP: R2/OD3/installation/cantilever interpreted by explicit fixed-gauge contract; local clearance only.\n";
            if(!cfg.parametric_b_sim) std::cerr<<"LEGACY_VIRTUAL: vertex_to_B_axis_center_distance is diagnostic only; select explicit hypothesis to activate.\n";
            std::cout<<std::setprecision(15)
                <<"KINEMATICS_MODEL="<<(cfg.parametric_b_sim?"PARAMETRIC_KINEMATICS_SIM":"LEGACY_VIRTUAL")
                <<"\nVERTEX_TO_B_MM="<<cfg.vertex_to_B_axis_center_distance
                <<"\nB_DISTANCE_APPLIED="<<(cfg.parametric_b_sim?"YES_HYPOTHETICAL":"NO")
                <<"\nNC_DIALECT="<<dialectName(cfg)<<"\nMACHINING_DIAMETER="<<cfg.machining_diameter
                <<"\nREQUESTED_PERIOD_S="<<cfg.sample_period_s<<'\n';
            RunDirectory run(cfg,args.config,args.command=="--geometry");
            runGeometry(cfg);
            if(args.command=="--geometry") {
                const auto effective=effectiveConfigText(cfg);
                writeTextFile("outputs/Effective_Config.ini",effective);
                writeTextFile("outputs/Input_Config.ini",cfg.source_config_text);
                writeTextFile("outputs/Derived_Parameters.csv","parameter,value,unit\ngeometry_sample_count,"+std::to_string(cfg.geometry_sample_count)+",count\n");
                writeTextFile("outputs/Run_Manifest.json","{\n  \"software_version\": \"R02-CFG03\",\n  \"original_config_sha256\": \""+cfg.source_sha256+"\",\n  \"effective_config_sha256\": \""+sha256(effective)+"\",\n  \"verification\": \"GEOMETRY_ONLY_NO_NC\",\n  \"PHYSICAL_MACHINE_STATUS\": \"BLOCKED\",\n  \"GM5_NATIVE_COMPATIBILITY_STATUS\": \"BLOCKED\",\n  \"PRODUCTION_APPROVAL\": \"NO-GO\",\n  \"EXPORT_SCOPE\": \"SIMULATION_ONLY\"\n}\n");
                writeAcceptanceReport(cfg,"reports/PROJECT_CODE_A_ACCEPTANCE_REPORT.md",nullptr,0,false);
            } else (void)runGenerateAndVerify(cfg,args);
            // Keep historical nested paths for old readers. Publish canonical
            // names in the same staged transaction without duplicating large CSVs.
            auto expose=[](const fs::path& src,const fs::path& dst) {
                std::error_code ec;
                fs::create_hard_link(src,dst,ec);
                if(ec)fs::copy_file(src,dst);
            };
            const auto profile=cfg.fullDiameter()?"outputs/Full_Diameter_Workpiece_Profile.csv":"outputs/Workpiece_Asphere_Profile.csv";
            expose(profile,"Workpiece_Profile.csv");
            if(args.command!="--geometry") expose(ncPath(cfg),cfg.fullDiameter()?"CUSTOMER_VSIM_001_SIM_ONLY.nc":"CUSTOMER_VSIM_001_SIM_ONLY.cn");
            for(const auto& item:fs::directory_iterator("outputs")) {
                auto name=item.path().filename();
                if(name=="Run_Manifest.json" && args.command!="--geometry")continue;
                if(name.extension()==".ini"||name.extension()==".json"||name.extension()==".csv"||name.extension()==".txt")
                    expose(item.path(),name);
            }
            run.publish();return 0;
        }
        if(cfg.cfg01 && args.command=="--verify") {
            if(args.run_dir.empty()||!args.assume_mm||!(args.feed>0)) throw std::runtime_error("CFG01 verify needs --run-dir, mm assumption and effective feed");
            const auto historyRoot=args.run_dir.parent_path();
            if(historyRoot.filename()=="history" && fs::exists(historyRoot.parent_path()/".cfg03-pending")){
                const auto pending=readTextFile(historyRoot.parent_path()/".cfg03-pending");
                if(args.run_dir.filename()=="run-"+pending &&
                   (!fs::exists(historyRoot.parent_path()/"latest/.cfg03-run") ||
                    readTextFile(historyRoot.parent_path()/"latest/.cfg03-run")!=pending))
                    throw std::runtime_error("history not committed");
            }
            if(readTextFile(args.run_dir/"outputs/Effective_Config.ini")!=effectiveConfigText(cfg)) throw std::runtime_error("effective config differs from run snapshot");
            const auto tr=generateTrajectory(cfg,args.feed);
            const auto text=readTextFile(args.run_dir/ncPath(cfg));
            const auto manifest=readTextFile(args.run_dir/"outputs/Run_Manifest.json");
            // Hash binding protects accidental mismatches, not authenticity against coordinated malicious edits.
            const auto alias=(!cfg.fullDiameter()&&fs::exists(args.run_dir/"CUSTOMER_VSIM_001_SIM_ONLY.cn"))?"CUSTOMER_VSIM_001_SIM_ONLY.cn":"CUSTOMER_VSIM_001_SIM_ONLY.nc";
            if(readTextFile(args.run_dir/alias)!=text)throw std::runtime_error("NC alias mismatch");
            if(manifest.find("\"nc_sha256\": \""+sha256(text)+"\"")==std::string::npos || manifest.find("\"effective_config_sha256\": \""+sha256(effectiveConfigText(cfg))+"\"")==std::string::npos) throw std::runtime_error("run manifest digest mismatch");
            const auto v=cfg.xzb_candidate?verifyXZBCandidate(cfg,tr,text):verifyGcode(cfg,tr,text,parseGcode(text));
            if(v.pass) {
                enforceCfg01MidpointPolicy(cfg,v);
                const auto input=readTextFile(args.run_dir/"Input_Config.ini");
                auto rootManifest=manifest;
                if(manifest.find("R02-CFG03")!=std::string::npos){
                    const auto name=ncPath(cfg).filename().string();
                    rootManifest.replace(rootManifest.find(name),name.size(),alias);
                    const auto id=readTextFile(args.run_dir/".cfg03-run");
                    if(manifest.find("\"run_id\": \""+id+"\"")==std::string::npos ||
                       manifest.find("\"nodes\": "+std::to_string(tr.samples.size())+",")==std::string::npos ||
                       manifest.find("\"dialect\": \""+dialectName(cfg)+"\"")==std::string::npos ||
                       manifest.find("\"PRODUCTION_APPROVAL\": \"NO-GO\"")==std::string::npos ||
                       manifest.find("\"EXPORT_SCOPE\": \"SIMULATION_ONLY\"")==std::string::npos ||
                       manifest.find("\"GM5_NATIVE_COMPATIBILITY_STATUS\": \"BLOCKED\"")==std::string::npos ||
                       manifest.find("\"PHYSICAL_MACHINE_STATUS\": \"BLOCKED\"")==std::string::npos)
                        throw std::runtime_error("history id or metadata mismatch");
                }
                if(readTextFile(args.run_dir/"Run_Manifest.json")!=rootManifest ||
                    readTextFile(args.run_dir/"Effective_Config.ini")!=effectiveConfigText(cfg) ||
                    readTextFile(args.run_dir/"outputs/Input_Config.ini")!=input ||
                    manifest.find("\"original_config_sha256\": \""+sha256(input)+"\"")==std::string::npos)
                    throw std::runtime_error("history snapshot mismatch");
            }
            std::cout<<"ROUNDTRIP="<<(v.pass?"PASS":"FAIL")<<' '<<v.detail<<'\n';return v.pass?0:2;
        }
        if (args.command == "--geometry") {
            runGeometry(cfg);
            writeAcceptanceReport(cfg, "reports/PROJECT_CODE_A_ACCEPTANCE_REPORT.md", nullptr, 0.0, false);
            return 0;
        }
        if (args.command == "--generate" || args.command == "--all") {
            runGeometry(cfg);
            const auto v = runGenerateAndVerify(cfg, args);
            (void)v;
            return 0;
        }
        if (args.command == "--verify") {
            if (!args.assume_mm || !(args.feed > 0.0)) throw std::runtime_error("--verify requires the same explicit mm/feed simulation inputs used for generation");
            const auto tr = generateTrajectory(cfg, args.feed);
            const auto text = readTextFile(ncPath(cfg));
            const auto parsed = parseGcode(text);
            const auto v = verifyGcode(cfg, tr, text, parsed);
            writeVerificationReport(cfg, tr, v, "reports/GCode_Validation_Report.md", true);
            writeAcceptanceReport(cfg, "reports/PROJECT_CODE_A_ACCEPTANCE_REPORT.md", &v, args.feed, true);
            std::cout << "ROUNDTRIP=" << (v.pass ? "PASS" : "FAIL") << '\n';
            return v.pass ? 0 : 2;
        }
        printUsage();
        return 2;
    } catch (const std::exception& e) {
        if(args.command=="--all"||args.command=="--generate")reportRejected(attempt,args.config);
        std::cerr<<"Check section, value, units and model in docs/PARAMETER_REFERENCE.md\n";
        std::cerr << "PROJECT_CODE_A_ERROR: " << e.what() << '\n';
        return 2;
    }
}
