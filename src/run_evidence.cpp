#include "project_a.hpp"
#include "coordinate_system.hpp"
#include "r01/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace project_a {
namespace fs=std::filesystem;
namespace {
std::ofstream csv(const char* name,const char* header) {
    std::ofstream f;
    f.exceptions(std::ios::failbit|std::ios::badbit);
    f.open(fs::path("outputs")/name,std::ios::binary);
    f.imbue(std::locale::classic());
    f<<header<<'\n'<<std::setprecision(17);
    return f;
}
// Full sphere is conservative relative to a cap. For a surface of revolution
// the nearest azimuth is in the plane of the center; check both signed sides.
// Finite search, no holder/fixture or continuous collision certificate.
void checkCapEnvelope(const Config& cfg,const Trajectory& tr) {
    const double R=cfg.tool_shape_R2;
    std::vector<std::pair<double,double>> surface;
    for(int j=-500;j<=500;++j) {
        const double x=cfg.conditional_asphere_end_radius*(j/500.0);
        surface.emplace_back(x,evaluateSignedMeridian(cfg,x).sag);
    }
    const auto count=std::min<std::size_t>(500,tr.samples.size()-1);
    double gap=1e100;
    for(std::size_t i=0;i<=count;++i) {
        const double u=tr.samples[i*(tr.samples.size()-1)/count].path_coordinate;
        const auto p=evaluateSignedMeridian(cfg,u);
        for(const auto& v:surface) {
            const double h=std::hypot(u+R*p.normal_r-v.first,p.sag+R*p.normal_z-v.second)-R;
            if(!(h>=-1e-10))throw std::runtime_error("BLOCKED: sampled sphere intersects ASP");
            gap=std::min(gap,h);
        }
    }
    auto f=csv("Cap_Envelope.csv","poses,surface_points,min_sampled_gap_mm,scope");
    f<<count+1<<','<<surface.size()<<','<<gap<<",ASP_ONLY_NO_FIXTURE_CERTIFICATE\n"; f.close();
}
}

// R01 candidates A and C, and the implied radius for B. No path planner
// receives these values. Signed curvature on the upper branch is -1/R.
void writeProfileCandidates(const Config& c) {
    auto f=csv("Profile_Research.csv","status,tangent_r,requested_r,mismatch_mm,cut_slope,fit_radius,asp_signed_k,arc_signed_k,platform_signed_k,outer_r");
    const double re=c.connection_radius_start_diameter/2;
    if(re>c.conditional_asphere_end_radius || re>kConditionalAspRadiusLimit ||
       !(c.platform_start_diameter>2*re) || c.polish_diameter>1e4 || c.connection_radius>1e4) {
        f<<"BLOCKED_DOMAIN,,,,,,,,,\n";f.close();return;
    }
    r01::Config r{c.R0,c.K,c.A,2*re,c.connection_radius,c.platform_start_diameter,c.polish_diameter,c.tool_shape_R2,c.tool_outer_diameter};
    r01::ArcCandidate arc;
    double fit=0;
    try {
        arc=r01::buildArcCandidate(r,c.connection_radius);
        fit=r01::radiusRequiredForHorizontalPlatform(r);
    } catch(const std::runtime_error&) {
        f<<"BLOCKED_DOMAIN,,,,,,,,,\n";f.close();return;
    }
    if(!std::isfinite(fit)||!std::isfinite(arc.platform_slope)||!(arc.tangent_r>re)||
       arc.tangent_r>r.polish_radius() || !std::isfinite(arc.asphere_curvature)) {
        f<<"BLOCKED_BRANCH,,,,,,,,,\n";f.close();return;
    }
    f<<"RESEARCH_ONLY_NO_NC,"<<arc.tangent_r<<','<<arc.platform_r<<','<<arc.radial_mismatch<<','
     <<arc.platform_slope<<','<<fit<<','<<arc.asphere_curvature<<','<<-1/arc.radius<<",0,"<<r.polish_radius()<<'\n';
    f.close();
    auto out=csv("Composite_Research_Only.csv","hypothesis,region,signed_meridian_mm,z_mm");
    // Ordered signed profile including the vertex exactly once. Preserve R2.
    for(int h=0;h<2;++h) {
        const double end=h?arc.platform_r:arc.tangent_r, z=h?arc.platform_z:arc.tangent_z;
        for(int i=-500;i<=500;++i) {
            int k=std::abs(i);double x,y;const char* region;
            if(k<=250) {x=re*(k/250.0);y=evaluateAsphere(c,x).sag;region="ASP";}
            else if(k<=400) {x=re+(end-re)*((k-250)/150.0);y=r01::arcPointAtRadius(arc,x).z;region="ARC";}
            else {x=end+(r.polish_radius()-end)*((k-400)/100.0);y=z;region="PLATFORM";}
            out<<(h?"C_DRAWING_CUT":"A_HORIZONTAL")<<','<<region<<','<<(i<0?-x:x)<<','<<y<<'\n';
        }
    }
    out.close();
}

void writeRunEvidence(const Config& cfg,const Trajectory& tr,const Verification& v,const std::string& nc) {
    if(!v.pass)throw std::runtime_error("unverified run");
    if(cfg.cap_gauge_sim)checkCapEnvelope(cfg,tr);
    auto a=csv("Machine_Axis_Trajectory.csv","time_s,signed_meridian_mm,contact_candidate_z_mm,X_relative_mm,Z_relative_mm,B_deg,X_velocity_mm_s,Z_velocity_mm_s,B_velocity_deg_s,X_accel_mm_s2,Z_accel_mm_s2,B_accel_deg_s2,scope");
    auto vel=csv("Machine_Axis_Velocity.csv","time_s,X_mm_s,Z_mm_s,B_deg_s,C_diagnostic_deg_s");
    auto acc=csv("Machine_Axis_Acceleration.csv","time_s,X_mm_s2,Z_mm_s2,B_deg_s2,C_diagnostic_deg_s2");
    auto sp=csv("Spindle_Phase_Diagnostic.csv","time_s,workpiece_rpm_virtual,tool_rpm_virtual,C_phase_deg,tool_phase_deg");
    auto ct=csv("Contact_Point_Trajectory.csv","time_s,signed_meridian_mm,sag_mm,nx,nz,W_X_mm,W_Y_mm,W_Z_mm,scope");
    auto kin=csv("Kinematic_Compensation_Diagnostic.csv","time_s,signed_meridian_mm,delta_X_vs_virtual_mm,delta_Z_vs_virtual_mm,fk_residual_mm,normal_alignment_error,physical_compensation,scope");
    auto tool=csv("Tool_Center_Trajectory.csv","time_s,signed_meridian_mm,point_target_X,point_target_Z,sphere_center_X,sphere_center_Z,gauge_X,gauge_Z,contact_residual_mm,cap_half_angle_deg,scope");
    auto m=csv("NC_Block_Mapping.csv","nc_line,time_s,signed_meridian_mm,contact_candidate_z_mm,X_mm,Z_mm,B_deg,F_xz_candidate,modal_positive_E,modal_negative_E,C_phase_deg,tool_phase_deg,config_sha256,scope,tool_center_X,tool_center_Z,F_inverse_min,physical_line,verification,command");
    const auto digest=sha256(effectiveConfigText(cfg));
    const auto cap=cfg.cap_gauge_sim?hypotheticalCapGauge(cfg):CapGaugeHypothesis{};
    const char* scope=cfg.cap_gauge_sim?"HYPOTHETICAL_B_CAP_GAUGE":cfg.parametric_b_sim?"HYPOTHETICAL_B_POINT":"LEGACY_VIRTUAL";
    std::istringstream blocks(nc);
    std::string line,ep,en;
    std::size_t i=0,lineno=0;
    double maxFk=0,maxNormal=0,maxContact=0;
    while(std::getline(blocks,line)) {
        ++lineno;
        std::istringstream row(line);std::string word,N,cmd;
        if(!(row>>cmd))continue;
        if(cmd[0]=='N'){N=cmd.substr(1);row>>cmd;}
        if(cmd!="G1" && cmd!=(cfg.xzb_candidate?"G56":"G0"))continue;
        const auto& s=tr.samples.at(i++);
        const auto p=evaluateSignedMeridian(cfg,s.path_coordinate);
        std::string x,z,b,feed;
        while(row>>word)switch(word[0]) {
            case 'X':x=word.substr(1);break;
            case 'Z':z=word.substr(1);break;
            case 'B':b=word.substr(1);break;
            case 'F':feed=word.substr(1);break;
            case 'E':(word.at(1)=='-'?en:ep)=word.substr(1);break;
        }
        if(x.empty()||z.empty()||b.empty()||(i>1&&feed.empty()))throw std::runtime_error("missing parsed NC fields");
        const double t=s.time_s,u=s.path_coordinate,spin=6*cfg.tool_rpm*t,phi=-s.c_deg*kPi/180;
        a<<t<<','<<u<<','<<p.sag<<','<<s.x<<','<<s.z<<','<<s.b_deg<<','<<s.x_velocity<<','<<s.z_velocity<<','<<s.b_velocity_deg_s<<','<<s.x_acceleration<<','<<s.z_acceleration<<','<<s.b_acceleration_deg_s2<<','<<scope<<'\n';
        vel<<t<<','<<s.x_velocity<<','<<s.z_velocity<<','<<s.b_velocity_deg_s<<','<<s.c_velocity_deg_s<<'\n';
        acc<<t<<','<<s.x_acceleration<<','<<s.z_acceleration<<','<<s.b_acceleration_deg_s2<<','<<s.c_acceleration_deg_s2<<'\n';
        sp<<t<<','<<cfg.workpiece_rpm<<','<<cfg.tool_rpm<<','<<s.c_deg<<','<<spin<<'\n';
        ct<<t<<','<<u<<','<<p.sag<<','<<p.normal_r<<','<<p.normal_z<<','<<u*std::cos(phi)<<','<<u*std::sin(phi)<<','<<p.sag<<','<<scope<<'\n';
        kin<<t<<','<<u<<','<<s.x-u<<','<<s.z-p.sag<<',';
        if(cfg.parametric_b_sim)kin<<s.fk_residual_mm<<','<<s.alignment_error;
        else kin<<',';
        kin<<",NONE,"<<scope<<'\n';
        maxFk=std::max(maxFk,s.fk_residual_mm);maxNormal=std::max(maxNormal,s.alignment_error);
        m<<N<<','<<t<<','<<u<<','<<p.sag<<','<<x<<','<<z<<','<<b<<','<<(cfg.xzb_candidate?feed:"")<<','<<ep<<','<<en<<','<<s.c_deg<<','<<spin<<','<<digest<<','<<scope<<',';
        if(cfg.cap_gauge_sim) {
            const double cx=s.x-(cap.base_distance-cfg.cantilever_distance_mm)*cap.axis_x;
            const double cz=s.z-(cap.base_distance-cfg.cantilever_distance_mm)*cap.axis_z;
            const double L=cfg.vertex_to_B_axis_center_distance,w=std::hypot(1.,p.d1);
            const double px=(u+p.d1*(L+p.sag))/w,pz=(L+p.sag-u*p.d1)/w-L;
            const double res=std::hypot(cx-px,cz-cap.radius-pz);
            if(!(res<=1e-10))throw std::runtime_error("cap back substitution failed");
            maxContact=std::max(maxContact,res);
            tool<<t<<','<<u<<','<<px<<','<<pz<<','<<cx<<','<<cz<<','<<s.x<<','<<s.z<<','<<res<<','<<cap.half_angle_deg<<','<<scope<<'\n';
            m<<cx<<','<<cz;
        } else m<<',';
        m<<','<<(cfg.xzb_candidate?"":feed)<<','<<lineno<<",PASS_CPP_INDEPENDENT_PARSE,"<<cmd<<'\n';
    }
    if(i!=tr.samples.size())throw std::runtime_error("NC mapping count mismatch");
    a.close();vel.close();acc.close();ct.close();sp.close();kin.close();m.close();tool.close();
    auto f=csv("Precision_Summary.csv","metric,value,unit,scope");
    f<<"X_midpoint,"<<v.midpoint_x_chord_error.max_abs<<",mm,sampled\nZ_midpoint,"<<v.midpoint_z_chord_error.max_abs<<",mm,sampled\nB_midpoint,"<<v.midpoint_b_chord_error.max_abs<<",deg,sampled\n"
     <<"X_quantization,"<<v.x_position_error.max_abs<<",mm,node\nZ_quantization,"<<v.z_position_error.max_abs<<",mm,node\nB_quantization,"<<v.b_position_error.max_abs<<",deg,node\n";
    if(cfg.parametric_b_sim)f<<"FK,"<<maxFk<<",mm,hypothesis\nnormal,"<<maxNormal<<",dimensionless,hypothesis\n";
    if(cfg.cap_gauge_sim)f<<"cap_residual,"<<maxContact<<",mm,hypothesis\n";
    else f<<"tool_center,,mm,BLOCKED_NO_CONTACT_MODEL\n";
    f<<"physical_compensation,,,BLOCKED\ncontroller_execution,,,NOT TESTED\n";f.close();
}
} // namespace project_a
