#include "project_a.hpp"
#include "coordinate_system.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace project_a {
namespace {
// This is an offline XZ-length candidate contract, NOT a GM5 interpolation certificate.
struct Block {double x{},z{},b{},f{},ep{},en{};};
struct Candidate {std::vector<Block> nodes;};
double rounded(double v,int places) {
    std::ostringstream s;s.imbue(std::locale::classic());s<<std::fixed<<std::setprecision(places)<<v;
    std::istringstream in(s.str());in.imbue(std::locale::classic());double result{};in>>result;return result;
}
std::pair<double,double> accelBounds(const std::vector<Block>& nodes,const Trajectory& tr) {
    double up=0,down=0,prev=0,prevdt=0;
    for(std::size_t i=1;i<nodes.size();++i) {
        double dt=tr.samples[i].time_s-tr.samples[i-1].time_s;
        double a=(nodes[i].f-prev)/(i==1?dt/2:(prevdt+dt)/2);
        up=std::max(up,a);down=std::max(down,-a);prev=nodes[i].f;prevdt=dt;
    }
    down=std::max(down,2*prev/prevdt);
    // Round up so decimal serialization cannot weaken the nominal envelope.
    return {std::ceil(up*1e6)/1e6,std::ceil(down*1e6)/1e6};
}
// Independent tokenizer, fixed decimal grammar, exact command/field order and row count.
Candidate parseCandidate(const std::string& text,std::size_t count) {
    Candidate c;std::istringstream in(text);in.imbue(std::locale::classic());std::string line;
    auto tokens=[&](){if(!std::getline(in,line)||line.empty()) throw std::runtime_error("missing candidate line");std::istringstream row(line);std::vector<std::string> v;std::string t;while(row>>t)v.push_back(t);return v;};
    auto value=[](const std::string& s,char field,int digits){
        if(s.size()<3||s[0]!=field)throw std::runtime_error("candidate field mismatch");
        const auto n=s.substr(1);const auto dot=n.find('.');const std::size_t start=n[0]=='-'?1:0;
        if(dot==std::string::npos||dot<=start||n.size()-dot-1!=static_cast<std::size_t>(digits)||n.substr(start,dot-start).find_first_not_of("0123456789")!=std::string::npos||n.substr(dot+1).find_first_not_of("0123456789")!=std::string::npos)throw std::runtime_error("candidate numeric grammar");
        std::istringstream v(n);v.imbue(std::locale::classic());double d{};if(!(v>>d)||!v.eof()||!std::isfinite(d))throw std::runtime_error("candidate invalid number");return d;
    };
    if(tokens()!=std::vector<std::string>{"N10","G90"})throw std::runtime_error("candidate G90");
    auto t=tokens();if(t.size()!=5||t[0]!="N15"||t[1]!="G56")throw std::runtime_error("candidate datum");
    c.nodes.push_back({value(t[2],'X',9),value(t[3],'Z',9),value(t[4],'B',9),0,0,0});
    for(std::size_t i=1;i<count;++i) {
        t=tokens();if(t.size()!=(i==1?8:6)||t[0]!="N"+std::to_string(10*(i+1))||t[1]!="G1")throw std::runtime_error("candidate G1 numbering or fields");
        Block b{value(t[2],'X',9),value(t[3],'Z',9),value(t[4],'B',9),value(t[5],'F',12),0,0};
        if(!(b.f>0))throw std::runtime_error("candidate nonpositive F");
        if(i==1){b.ep=value(t[6],'E',6);b.en=value(t[7],'E',6);if(!(b.ep>0&&b.en<0))throw std::runtime_error("candidate E signs");}
        c.nodes.push_back(b);
    }
    if(std::getline(in,line))throw std::runtime_error("candidate extra line");
    return c;
}
}
std::string generateXZBCandidate(const Config& cfg,const Trajectory& tr,bool assumed_mm) {
    validateConfig(cfg);
    if(!assumed_mm||!cfg.xzb_candidate||tr.samples.size()<3||tr.samples.size()>cfg.max_trajectory_segments+1||tr.samples.size()>kMaxCandidateSegments+1)throw std::runtime_error("candidate requires bounded full diameter and mm assumption");
    std::vector<Block> nodes;nodes.reserve(tr.samples.size());
    for(const auto& s:tr.samples)nodes.push_back({rounded(s.x,9),rounded(s.z,9),rounded(s.b_deg,9),0,0,0});
    for(std::size_t i=1;i<nodes.size();++i){auto& a=nodes[i];const auto& b=nodes[i-1];double dt=tr.samples[i].time_s-tr.samples[i-1].time_s;
        a.f=rounded(std::hypot(a.x-b.x,a.z-b.z)/dt,12);if(!(a.f>0)||!std::isfinite(a.f))throw std::runtime_error("candidate zero XZ length or invalid F; no output");}
    const auto e=accelBounds(nodes,tr);if(!(e.first>0&&e.second>0)||!std::isfinite(e.first)||!std::isfinite(e.second))throw std::runtime_error("candidate invalid acceleration envelope");
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::fixed<<std::setprecision(9)<<"N10 G90\nN15 G56 X"<<nodes.front().x<<" Z"<<nodes.front().z<<" B"<<nodes.front().b<<'\n';
    for(std::size_t i=1;i<nodes.size();++i){const auto& a=nodes[i];out<<'N'<<10*(i+1)<<" G1 X"<<std::setprecision(9)<<a.x<<" Z"<<a.z<<" B"<<a.b<<" F"<<std::setprecision(12)<<a.f;if(i==1)out<<" E"<<std::setprecision(6)<<e.first<<" E"<<-e.second;out<<'\n';}
    return out.str();
}
Verification verifyXZBCandidate(const Config& cfg,const Trajectory& tr,const std::string& text) {
    validateConfig(cfg);
    if(!cfg.xzb_candidate || tr.samples.size()<3) throw std::runtime_error("invalid candidate validation context");
    Verification v;const auto c=parseCandidate(text,tr.samples.size());const auto& n=c.nodes;
    const auto e=accelBounds(n,tr);
    if(std::abs(n[1].ep-e.first)>1e-8||std::abs(-n[1].en-e.second)>1e-8)throw std::runtime_error("candidate E envelope mismatch");
    v.pass=true;v.axes_complete=true;v.quantization_ok=true;v.time_reconstruction=true;v.velocity_limits=true;v.acceleration_limits=true;
    double vx0=0,vz0=0,vb0=0,dt0=0;
    for(std::size_t i=0;i<n.size();++i){const auto& s=tr.samples[i];const auto& a=n[i];
        if(cfg.parametric_b_sim){
            // Algebraic cross-check and inverse rotation, separate from the trigonometric implementation.
            const auto g=evaluateSignedMeridian(cfg,s.path_coordinate);
            const double nrm=std::hypot(1.0,g.d1),L=cfg.vertex_to_B_axis_center_distance;
            double ox=0,oz=0;
            if(cfg.cap_gauge_sim){
                // Independent gauge relation using cap base distance and fixed-axis projection.
                const double R=cfg.tool_shape_R2,a=cfg.tool_outer_diameter/2;
                const double d=std::sqrt(R*R-a*a),angle=cfg.tool_installation_angle_deg*kPi/180;
                ox=(d-cfg.cantilever_distance_mm)*std::sin(angle);oz=R-(d-cfg.cantilever_distance_mm)*std::cos(angle);
                const double cx=s.x-ox,cz=s.z-oz+R;
                if(std::abs(std::hypot(s.x-ox-cx,s.z-oz-cz)-R)>1e-10)throw std::runtime_error("conditional sphere contact residual");
            }
            const double xref=(s.path_coordinate+g.d1*(g.sag+L))/nrm+ox;
            const double zref=(g.sag+L-g.d1*s.path_coordinate)/nrm-L+oz;
            const double uback=(s.x-ox-g.d1*(s.z-oz+L))/nrm;
            const double zback=(g.d1*(s.x-ox)+s.z-oz+L)/nrm-L;
            if(std::max({std::abs(s.x-xref),std::abs(s.z-zref),std::abs(uback-s.path_coordinate),std::abs(zback-g.sag)})>1e-10)throw std::runtime_error("hypothetical planar FK/inverse transform cross-check failed");
        }
        v.x_position_error.max_abs=std::max(v.x_position_error.max_abs,std::abs(a.x-s.x));v.z_position_error.max_abs=std::max(v.z_position_error.max_abs,std::abs(a.z-s.z));v.b_position_error.max_abs=std::max(v.b_position_error.max_abs,std::abs(a.b-s.b_deg));
        if(i==0)continue;
        const auto& p=n[i-1];const auto& prev=tr.samples[i-1];const double dt=s.time_s-prev.time_s;
        const double ds=std::hypot(a.x-p.x,a.z-p.z),reconstructed=ds/a.f;
        if(!(ds>0) || !(dt>0) || !std::isfinite(reconstructed) || std::abs(a.f-ds/dt)>1e-12 || std::abs(reconstructed-dt)>1e-8)v.time_reconstruction=false;
        v.max_time_error_s=std::max(v.max_time_error_s,std::abs(reconstructed-dt));
        const double vx=(a.x-p.x)/dt,vz=(a.z-p.z)/dt,vb=(a.b-p.b)/dt;
        v.max_x_velocity=std::max(v.max_x_velocity,std::abs(vx));v.max_z_velocity=std::max(v.max_z_velocity,std::abs(vz));v.max_b_velocity_deg_s=std::max(v.max_b_velocity_deg_s,std::abs(vb));
        if(std::abs(vx)>cfg.x_max_velocity+1e-5||std::abs(vz)>cfg.z_max_velocity+1e-5||std::abs(vb)>cfg.b_max_velocity+1e-5)v.velocity_limits=false;
        const double step=i==1?dt/2:(dt0+dt)/2;
        const double ax=std::abs(vx-vx0)/step,az=std::abs(vz-vz0)/step,ab=std::abs(vb-vb0)/step;
        v.max_x_acceleration=std::max(v.max_x_acceleration,ax);v.max_z_acceleration=std::max(v.max_z_acceleration,az);v.max_b_acceleration_deg_s2=std::max(v.max_b_acceleration_deg_s2,ab);
        // Quantized block-average derivatives: use inherited numerical tolerances; never assert actual controller derivatives.
        if(ax>cfg.x_max_acceleration+1e-3||az>cfg.z_max_acceleration+1e-3||ab>cfg.b_max_acceleration+1e-3)v.acceleration_limits=false;
        vx0=vx;vz0=vz;vb0=vb;dt0=dt;
        const auto m=evaluateTrajectoryAtTime(cfg,tr,(s.time_s+prev.time_s)/2);
        v.midpoint_x_chord_error.max_abs=std::max(v.midpoint_x_chord_error.max_abs,std::abs((p.x+a.x)/2-m.x));v.midpoint_z_chord_error.max_abs=std::max(v.midpoint_z_chord_error.max_abs,std::abs((p.z+a.z)/2-m.z));v.midpoint_b_chord_error.max_abs=std::max(v.midpoint_b_chord_error.max_abs,std::abs((p.b+a.b)/2-m.b_deg));
    }
    if(2*std::abs(vx0)/dt0>cfg.x_max_acceleration+1e-3||2*std::abs(vz0)/dt0>cfg.z_max_acceleration+1e-3||2*std::abs(vb0)/dt0>cfg.b_max_acceleration+1e-3)v.acceleration_limits=false;
    v.quantization_ok=std::max({v.x_position_error.max_abs,v.z_position_error.max_abs,v.b_position_error.max_abs})<=1.1e-9;
    v.pass=v.quantization_ok&&v.time_reconstruction&&v.velocity_limits&&v.acceleration_limits;
    v.detail=v.pass?"XZB syntax, quantized nodes, nominal XZ chord time, sampled dynamic constraints and E envelope passed; GM5 actual timing NOT TESTED. C and tool phase diagnostics only.":"XZB quantization, time or sampled dynamic check failed";return v;
}
} // namespace project_a
