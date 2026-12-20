#include "cnc/kinematics.hpp"
#include "coordinate_system.hpp"

#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace project_a {

Vec3 WorkpieceCoordinateSystem::surfacePoint(const Config& cfg, double r, double phi_rad) const {
    if (!std::isfinite(phi_rad)) throw std::runtime_error("surface azimuth must be finite");
    const auto p = evaluateAsphere(cfg, r);
    return {r * std::cos(phi_rad), r * std::sin(phi_rad), p.sag};
}

Vec3 SurfaceCoordinateSystem::positiveLocalZNormal(const Config& cfg, double r, double phi_rad) const {
    if (!std::isfinite(phi_rad)) throw std::runtime_error("surface azimuth must be finite");
    const auto p = evaluateAsphere(cfg, r);
    return {p.normal_r * std::cos(phi_rad), p.normal_r * std::sin(phi_rad), p.normal_z};
}

// Hypothesis only: B rotates workpiece in XZ plane, vertex offset (0,L),
// independent X/Z slides place a mathematical point target at the rotated surface point.
// R(B)=[[cos,-sin],[sin,cos]], B=-atan(z'). R(B)n=(0,1).
// Adapt the R01 geometry.cpp::buildSphericalCapCandidate formula, retaining R01 as research evidence.
// Hypothetical: R2 is sphere radius, OD is chord diameter, installation angle from -Z,
// 67 is gauge-to-cap-base-center along cap axis (NOT established by customer evidence).
CapGaugeHypothesis hypotheticalCapGauge(const Config& cfg) {
    const double R=cfg.tool_shape_R2, a=cfg.tool_outer_diameter/2, arm=cfg.cantilever_distance_mm;
    const double alpha=cfg.tool_installation_angle_deg*kPi/180;
    if(!std::isfinite(R)||!std::isfinite(a)||!std::isfinite(arm)||!std::isfinite(alpha)||R<=0||R>1000||a<=0||a>R||arm<0||arm>1000||std::abs(cfg.tool_installation_angle_deg)>=90) throw std::runtime_error("invalid hypothetical cap/gauge geometry");
    const double d=std::sqrt((R-a)*(R+a));
    if(std::cos(alpha)-d/R<=1e-10) throw std::runtime_error("BLOCKED: mathematical contact outside or on cap boundary");
    if(arm<d) throw std::runtime_error("BLOCKED: hypothetical gauge-to-base distance less than cap base offset");
    const double ax=std::sin(alpha),az=-std::cos(alpha);
    return {R,d,std::asin(a/R)*180/kPi,ax,az,(d-arm)*ax,R+(d-arm)*az};
}

AxisPathGeometry hypotheticalBGeometry(const Config& cfg,double u) {
    const auto p=evaluateSignedMeridian(cfg,u);
    const double L=cfg.vertex_to_B_axis_center_distance;
    const double den=1+p.d1*p.d1;
    const double b=-std::atan(p.d1), b1=-p.d2/den;
    const double b2=-p.d3/den+2*p.d1*p.d2*p.d2/(den*den);
    const double c=std::cos(b),s=std::sin(b);
    const double x=c*u-s*(p.sag+L), z=s*u+c*(p.sag+L);
    const double rx=c-s*p.d1, rz=s+c*p.d1;
    AxisPathGeometry g;
    g.x=x; g.z=z-L; g.b_deg=p.normal_angle_deg;
    if(cfg.cap_gauge_sim){
        const auto cap=hypotheticalCapGauge(cfg);
        const double nrm=std::hypot(1.0,p.d1);
        const double km=p.d2/(nrm*nrm*nrm),kt=u==0?p.d2:p.d1/(u*nrm);
        // Positive-normal-side sphere: necessary local gap curvature, not a global collision test.
        if(1/cap.radius-std::max(km,kt)<=1e-10) throw std::runtime_error("BLOCKED: hypothetical cap fails sampled local curvature clearance");
        g.x+=cap.gauge_offset_x;g.z+=cap.gauge_offset_z;
    }
    g.x1=rx-b1*z; g.z1=rz+b1*x;
    g.x2=-s*p.d2-2*b1*rz-b2*z-b1*b1*x;
    g.z2=c*p.d2+2*b1*rx+b2*x-b1*b1*z;
    g.b1_deg=b1*180/kPi;g.b2_deg=b2*180/kPi;
    for(double v:{g.x,g.z,g.x1,g.z1,g.x2,g.z2,g.b_deg,g.b1_deg,g.b2_deg}) if(!std::isfinite(v)) throw std::runtime_error("nonfinite hypothetical kinematics");
    return g;
}

// V05 Step03 forward and fixed-angle inverse on an explicit hypothetical
// branch. Machine origin at neutral vertex. Positive X command moves the
// workpiece along -X; positive Z translates the gauge along +Z.
// C is a diagnostic phase. For an axisymmetric workpiece, the material
// meridian in W rotates by -C so its spatial section stays fixed.
static void solveHypothesis(const Config& cfg, const AspherePoint& p, Sample& s) {
    namespace k = cnc::kinematics;
    using V = k::Vec3;
    const double L=cfg.vertex_to_B_axis_center_distance;
    const double b=p.normal_angle_deg*kPi/180, c=s.c_deg*kPi/180;
    const V zero{}, ez{0,0,1};
    const auto undoC=k::rotation(ez,-c);
    const V point=undoC*V{s.path_coordinate,0,p.sag};
    const V normal=undoC*V{p.normal_r,0,p.normal_z};
    V target=point;
    k::Geometry g;
    g.ex=V{-1,0,0}; g.ez=ez; g.bAxis=V{0,-1,0}; g.cAxis=ez;
    g.b0=V{0,0,-L}; g.arm=V{0,0,L};
    g.cMount=g.workMount=g.toolOrientation=k::identity();
    g.workOffset=g.deltaB=g.deltaC=g.toolMount=g.toolLever=zero;
    if(cfg.cap_gauge_sim) {
        const auto cap=hypotheticalCapGauge(cfg);
        target=k::sphereCenter(point,normal,cap.radius,1);
        g.toolOrientation=k::rotation({0,1,0},-cfg.tool_installation_angle_deg*kPi/180);
        g.toolLever=V{0,0,cap.base_distance-cfg.cantilever_distance_mm};
    }
    const k::Model model(g);
    // Numerical envelope only, never presented as actual machine travel.
    const k::Limits box{{-1e4,1e4},{-1e4,1e4},{-kPi/2,kPi/2},std::nullopt};
    const auto ik=model.inverseAtAngles(target,b,c,box,{1e-10,1e-10,1e-12});
    if(ik.status!=k::Status::solved || ik.candidates.size()!=1)
        throw std::runtime_error("V05 fixed-angle IK blocked: "+ik.detail);
    const auto q=ik.candidates.front().q;
    const auto fk=model.forward(q,6*cfg.tool_rpm*s.time_s*kPi/180);
    s.fk_residual_mm=k::norm(fk.tool.translation-(fk.work.translation+fk.work.rotation*target));
    s.alignment_error=k::norm(fk.work.rotation*normal-ez);
    const auto analytic=hypotheticalBGeometry(cfg,s.path_coordinate);
    if(!(s.fk_residual_mm<=1e-10 && s.alignment_error<=1e-11 &&
         std::abs(q.x-analytic.x)<=1e-10 && std::abs(q.z-analytic.z)<=1e-10))
        throw std::runtime_error("V05 IK/FK, normal or derivative-model consistency failure");
    s.x=q.x; s.z=q.z;
}

Sample VirtualMachineCoordinateSystem::mapReferencePoint(const Config& cfg, double r, double time_s) const {
    const double limit=pathRadius(cfg);
    if (!std::isfinite(r) || !std::isfinite(time_s) || r < (cfg.fullDiameter() ? -limit : 0.0) || r > limit || time_s < 0.0) {
        throw std::runtime_error("virtual coordinate mapping outside conditional domain");
    }
    const auto p = cfg.fullDiameter() ? evaluateSignedMeridian(cfg,r) : evaluateAsphere(cfg,r);
    Sample s;
    s.time_s = time_s;
    s.path_coordinate=r;
    s.r = std::abs(r);
    s.x = r;
    s.z = p.sag;
    s.b_deg = p.normal_angle_deg;
    s.c_deg = cfg.c_speed_deg_s * time_s;
    if(cfg.parametric_b_sim) solveHypothesis(cfg,p,s);
    s.c_velocity_deg_s = cfg.c_speed_deg_s;
    s.workpiece_rpm = cfg.workpiece_rpm;
    s.tool_rpm = cfg.tool_rpm;
    return s;
}

Vec3 CoordinateTransformation::apply(const Vec3& point) const {
    if (!transform_) throw std::runtime_error("coordinate transform is BLOCKED: no verified physical transform supplied");
    const auto& t = *transform_;
    for (double value : t.rotation) if (!std::isfinite(value)) throw std::runtime_error("rotation matrix contains non-finite value");
    if (!std::isfinite(t.translation.x) || !std::isfinite(t.translation.y) || !std::isfinite(t.translation.z)) {
        throw std::runtime_error("translation contains non-finite value");
    }
    constexpr double tol = 1e-8;
    for (int row = 0; row < 3; ++row) {
        for (int other = 0; other < 3; ++other) {
            double dot = 0.0;
            for (int col = 0; col < 3; ++col) dot += t.rotation[static_cast<std::size_t>(3 * row + col)] * t.rotation[static_cast<std::size_t>(3 * other + col)];
            const double expected = row == other ? 1.0 : 0.0;
            if (std::abs(dot - expected) > tol) throw std::runtime_error("rotation matrix is not orthonormal");
        }
    }
    const double det = t.rotation[0] * (t.rotation[4] * t.rotation[8] - t.rotation[5] * t.rotation[7])
                     - t.rotation[1] * (t.rotation[3] * t.rotation[8] - t.rotation[5] * t.rotation[6])
                     + t.rotation[2] * (t.rotation[3] * t.rotation[7] - t.rotation[4] * t.rotation[6]);
    if (std::abs(det - 1.0) > tol) throw std::runtime_error("rotation matrix determinant must be +1");
    return {
        t.rotation[0] * point.x + t.rotation[1] * point.y + t.rotation[2] * point.z + t.translation.x,
        t.rotation[3] * point.x + t.rotation[4] * point.y + t.rotation[5] * point.z + t.translation.y,
        t.rotation[6] * point.x + t.rotation[7] * point.y + t.rotation[8] * point.z + t.translation.z
    };
}

} // namespace project_a
