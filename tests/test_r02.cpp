#include "project_a.hpp"
#include "coordinate_system.hpp"
#include "gcode_postprocessor.hpp"
#include "simulation_engine.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <limits>
using namespace project_a;
static unsigned count=0;
void check(bool yes,const char* msg){++count;if(!yes)throw std::runtime_error(msg);}
void near(double a,double b,double e,const char* msg){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=e,msg);}
template<class F> void reject(F fn,const char* msg){bool rejected=false;try{fn();}catch(const std::exception&){rejected=true;}check(rejected,msg);}
std::string change(std::string s,const std::string& a,const std::string& b){auto pos=s.find(a);if(pos==std::string::npos)throw std::runtime_error("fixture not found: "+a);s.replace(pos,a.size(),b);return s;}
int main(int argc,char** argv){try{
    if(argc!=3)throw std::runtime_error("expected full and blocked configuration paths");
    const auto cfg=loadConfig(argv[1]);
    check(cfg.fullDiameter(),"full mode");near(cfg.machining_diameter,8.3,1e-14,"D");
    reject([&]{(void)loadConfig(argv[2]);},"D19 must reject");
    auto bad=cfg;bad.machining_diameter=std::numeric_limits<double>::quiet_NaN();reject([&]{(void)generateTrajectory(bad,.1);},"invalid D");
    bad=cfg;bad.machining_diameter=19;reject([&]{(void)generateTrajectory(bad,.1);},"public API D19 must reject");
    for(int i=0;i<=100;++i){double r=pathRadius(cfg)*i/100;auto a=evaluateSignedMeridian(cfg,-r),b=evaluateAsphere(cfg,r);
        near(a.sag,b.sag,1e-13,"even sag");near(a.d1,-b.d1,1e-13,"odd first derivative");near(a.d2,b.d2,1e-13,"even second derivative");near(a.d3,-b.d3,1e-12,"odd third derivative");near(a.normal_r,-b.normal_r,1e-13,"normal x symmetry");near(a.normal_z,b.normal_z,1e-13,"normal z symmetry");near(a.normal_angle_deg,-b.normal_angle_deg,1e-13,"B symmetry");}
    const VirtualMachineCoordinateSystem vm; const auto left=vm.mapReferencePoint(cfg,-4.15,0);
    near(left.x,-4.15,1e-12,"virtual coordinate signed API"); near(left.r,4.15,1e-12,"virtual coordinate radius");
    reject([&]{(void)vm.mapReferencePoint(cfg,-4.16,0);},"virtual map outside diameter");
    auto tr=generateTrajectory(cfg,.1); auto mid=tr.samples.size()/2;
    near(tr.samples.front().x,-4.15,1e-12,"left endpoint");near(tr.samples.back().x,4.15,1e-12,"right endpoint");near(tr.duration_s,83.1,1e-12,"full trapezoid time");
    near(tr.samples[mid].x,0,0,"explicit center");near(tr.samples[mid].x_velocity,.1,1e-12,"no center stop");near(tr.samples[mid].z,0,1e-14,"center sag");near(tr.samples[mid].b_deg,0,1e-14,"center B");
    std::size_t centers=0;for(std::size_t i=0;i<tr.samples.size();++i){auto s=tr.samples[i];auto m=tr.samples[tr.samples.size()-1-i];
        if(s.x==0)++centers;
        near(s.r,std::abs(s.x),1e-14,"nonnegative radius");near(s.x,-m.x,1e-12,"signed symmetry");near(s.z,m.z,1e-11,"sag symmetry");near(s.b_deg,-m.b_deg,1e-10,"B odd");near(s.c_deg,1200*s.time_s,1e-9,"C continuous");near(s.tool_rpm,200,1e-12,"tool speed");
        if(i){check(s.x>tr.samples[i-1].x,"strictly increasing X");check(s.time_s>tr.samples[i-1].time_s,"strict time");check(s.c_deg>tr.samples[i-1].c_deg,"strict C");}}
    check(centers==1,"one center");check(runVirtualPlayback(cfg,tr).playback_pass,"playback");
    auto alternate=generateTrajectory(cfg,.2);check(alternate.samples[alternate.samples.size()/2].x==0 && alternate.samples[alternate.samples.size()/2].x_velocity>0,"center with different feasible feed");
    reject([&]{(void)generateTrajectory(cfg,10);},"inherited high-feed feasibility boundary rejects (known baseline limitation)");
    // Triangular case: short explicit conditional diameter; one continuous pass remains.
    auto shortcfg=cfg;shortcfg.machining_diameter=.001;auto shorttr=generateTrajectory(shortcfg,.1);
    check(shorttr.cruise_time_s==0 && shorttr.samples[shorttr.samples.size()/2].x==0 && runVirtualPlayback(shortcfg,shorttr).playback_pass,"triangular full diameter");
    reject([&]{(void)generateR02Gcode(cfg,tr,false);},"explicit mm gate");
    reject([&]{(void)generateGcode(cfg,tr,true);},"wrong dialect");
    reject([&]{(void)GCodePostProcessor::emit(ControllerDialect::PanasonicAGM5CHE032T,cfg,tr,true);},"native remains blocked");
    auto nc=generateR02Gcode(cfg,tr,true);auto parsed=parseGcode(nc);check(parsed.saw_g56&&parsed.numbered_r02,"datum and numbers");
    check(verifyGcode(cfg,tr,nc,parsed).pass,"R02 roundtrip");
    auto mutate=[&](const std::string&a,const std::string&b,const char* msg){reject([&]{(void)parseGcode(change(nc,a,b));},msg);};
    mutate("N10 G90","G90","missing N");mutate("N15 G56","N10 G56","duplicate N");mutate("N15 G56","N15 G54","wrong G56");
    mutate("G56 X-4.150000000","G56 X0.000000000","wrong datum");mutate("G56 X-4.150000000","G56 B0 X-4.150000000","forbidden B in datum");
    mutate("N20 G21","N20 G56","duplicate G56");mutate("N30 G93","N30 G90","missing G93");mutate("N50 ( STATUS: SIMULATION_ONLY )","N50 ( STATUS: PRODUCTION )","safety metadata");
    mutate(" C6.000000000 F"," F","missing C");mutate(" C6.000000000 F"," Cnan F","nonfinite");mutate("F12000.000000000000","F0.000000000000","zero F");
    mutate(" B56.535326296"," B56.535326296 B56.535326296","duplicate B");mutate("N170 G1 X-4.149987500","N170 G1 X-4.150000000","duplicate X");
    reject([&]{(void)parseGcode(nc+"N166390 G90\n");},"trailing command");
    auto corrupt=change(nc," C6.000000000 F"," C7.000000000 F");check(!verifyGcode(cfg,tr,corrupt,parseGcode(corrupt)).pass,"C phase tamper caught");
    std::cout<<"R02 PASS assertions="<<count<<" samples="<<tr.samples.size()<<'\n';return 0;
}catch(const std::exception&e){std::cerr<<"R02 FAIL: "<<e.what()<<'\n';return 1;}}
