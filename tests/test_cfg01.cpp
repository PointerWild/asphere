#include "project_a.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace project_a;
namespace {
unsigned checks=0;
void check(bool value,const char* msg){++checks;if(!value)throw std::runtime_error(msg);}
std::string change(std::string text,const std::string& before,const std::string& after){auto p=text.find(before);if(p==std::string::npos)throw std::runtime_error("fixture not found: "+before);text.replace(p,before.size(),after);return text;}
template<class F> void reject(F fn,const char* msg){bool rejected=false;try{fn();}catch(const std::exception&){rejected=true;}check(rejected,msg);}
}
int main(int argc,char** argv){try{
    if(argc!=2)throw std::runtime_error("expected config fixture");
    const auto text=readTextFile(argv[1]);
    const auto cfg=loadConfigText(text);
    check(cfg.cfg01 && cfg.virtual_feed_mm_s && *cfg.virtual_feed_mm_s==.1,"schema and feed");
    check(sha256("")=="e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855","SHA empty");
    check(sha256("abc")=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad","SHA abc");
    check(sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq")=="248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1","SHA two-block padding");
    check(loadConfigText(effectiveConfigText(cfg)).c_speed_deg_s==1200,"effective snapshot reparse");
    auto mutation=[&](const std::string& a,const std::string& b,const char* label){reject([&]{(void)loadConfigText(change(text,a,b));},label);};
    mutation("A4=-5.62133110E-03\n","","missing coefficient");
    mutation("A2=0\n","A2=0\nA2=1\n","duplicate key");
    mutation("[motion]","[unknown]","unknown section");
    mutation("[motion]","[motion]\nfoo=1","unknown key");
    mutation("[motion]","[motion]\n[spindles]","duplicate section");
    mutation("virtual_feed_mm_s=0.1","virtual_feed_mm_s=nan","NaN");
    mutation("virtual_feed_mm_s=0.1","virtual_feed_mm_s=inf","Inf");
    mutation("virtual_feed_mm_s=0.1","virtual_feed_mm_s=-0.1","negative feed");
    mutation("virtual_feed_mm_s=0.1","virtual_feed_mm_s=0.1oops","invalid float suffix");
    mutation("A2=0","A2=1e9999","overflow");
    mutation("A2=0","A2=1e-9999","underflow");
    mutation("geometry_sample_count=501","geometry_sample_count=501.9","fractional integer");
    mutation("geometry_sample_count=501","geometry_sample_count=500","even geometry samples");
    mutation("geometry_sample_count=501","geometry_sample_count=99999999999999999999999999","integer overflow");
    mutation("workpiece_rpm=200","workpiece_rpm=401","unauthorized rpm");
    mutation("tool_rpm=200","tool_rpm=99","unauthorized tool rpm");
    mutation("sample_period_s=0.005","sample_period_s=0","zero period");
    mutation("X_max_velocity=250","X_max_velocity=0","axis limit zero");
    mutation("X_max_velocity=250","X_max_velocity=251","axis envelope not widened");
    mutation("machining_diameter=8.3","machining_diameter=19","D19 gate");
    mutation("conditional_asphere_end_radius=4.15","conditional_asphere_end_radius=9.5","evidence cannot be widened");
    mutation("R0=2.377203","R0=0.1","conic domain");
    mutation("contact_profile=UNKNOWN","contact_profile=SPHERE","unknown physical contact gate");
    mutation("compensation=NOT_APPLIED","compensation=APPLIED","compensation gate");
    mutation("production_approved=false","production_approved=true","production gate");
    mutation("allow_machine_export=false","allow_machine_export=true","machine export gate");
    mutation("simulation_only=true","simulation_only=false","simulation gate");
    mutation("length_unit=UNCONFIRMED","length_unit=mm","unit evidence gate");
    mutation("config_schema_version=1","config_schema_version=2","schema version");
    mutation("coordinate_decimals=9","coordinate_decimals=8","protected coordinates");
    mutation("feed_decimals=12","feed_decimals=13","protected F");
    mutation("line_number_step=10","line_number_step=5","protected N");
    mutation("output_directory=outputs","output_directory=../escape","output traversal");
    mutation("constraint_check_count=2001","constraint_check_count=1001","minimum grid");
    mutation("constraint_check_count=2001","constraint_check_count=2003","nested grid policy");
    mutation("velocity_search_max_iterations=80","velocity_search_max_iterations=79","minimum iterations");
    mutation("acceleration_safety_factor=0.5","acceleration_safety_factor=0.6","maximum factor");
    mutation("max_trajectory_segments=2000000","max_trajectory_segments=2000001","absolute resource cap");
    mutation("[virtual_motion]","[virtual_motion]\nC_speed_deg_s=1800","duplicate C inconsistent");
    mutation("pass_count=1","pass_count=2","unsupported multiple pass");
    mutation("direction=LEFT_TO_RIGHT","direction=RIGHT_TO_LEFT","unsupported direction");
    auto changed=loadConfigText(change(text,"workpiece_rpm=200","workpiece_rpm=300"));
    check(changed.c_speed_deg_s==1800&&changed.tool_rpm==200,"C derived and independent tool");
    const auto base=generateTrajectory(cfg,*cfg.virtual_feed_mm_s);
    const auto more=generateTrajectory(changed,*changed.virtual_feed_mm_s);
    check(more.samples.back().c_deg==1800*more.duration_s && more.duration_s==base.duration_s,"spindle phase actual");
    changed=loadConfigText(change(text,"constraint_check_count=2001","constraint_check_count=4001"));
    check(generateTrajectory(changed,.1).constraint_points_per_scan==4001,"grid used");
    changed=loadConfigText(change(text,"max_trajectory_segments=2000000","max_trajectory_segments=16619"));
    reject([&]{(void)generateTrajectory(changed,.1);},"segment cap in planner");
    changed=loadConfigText(change(change(text,"sample_period_s=0.005","sample_period_s=0.006"),"max_trajectory_segments=2000000","max_trajectory_segments=13851"));
    reject([&]{(void)generateTrajectory(changed,.1);},"cap after even adjustment");
    changed=loadConfigText(change(text,"velocity_search_max_iterations=80","velocity_search_max_iterations=120"));
    check(changed.velocity_search_max_iterations==120,"iterations parsed");
    auto conservative=loadConfigText(change(change(text,"virtual_radial_acceleration_mm_s2=1.0","virtual_radial_acceleration_mm_s2=1000"),"acceleration_safety_factor=0.5","acceleration_safety_factor=0.25"));
    auto ref=conservative;ref.acceleration_safety_factor=.5;
    auto tr1=generateTrajectory(ref,.1),tr2=generateTrajectory(conservative,.1);
    check(tr2.radial_acceleration_mm_s2<tr1.radial_acceleration_mm_s2,"conservative factor changes clipped acceleration");
    std::cout<<"CFG01 C++ checks="<<checks<<" PASS; independent SHA vectors; numerical policy active\n";return 0;
}catch(const std::exception& e){std::cerr<<"CFG01 FAIL: "<<e.what()<<'\n';return 1;}}
