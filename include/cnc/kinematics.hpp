#pragma once
#include <array>
#include <optional>
#include <vector>
#include <string>
namespace cnc::kinematics {
constexpr double pi=3.1415926535897932384626433832795;
struct Vec3 { double x{},y{},z{}; };
Vec3 operator+(Vec3,Vec3); Vec3 operator-(Vec3,Vec3); Vec3 operator*(double,Vec3);
double dot(Vec3,Vec3); Vec3 cross(Vec3,Vec3); double norm(Vec3);
using Mat3=std::array<std::array<double,3>,3>;
using Mat4=std::array<std::array<double,4>,4>;
using Mat2H=std::array<std::array<double,3>,3>;
Mat3 identity(); Mat3 rotation(Vec3 axis,double radians); Mat3 transpose(Mat3); Mat3 operator*(Mat3,Mat3); Vec3 operator*(Mat3,Vec3);
Mat4 homogeneous(Mat3,Vec3); Mat4 multiply(Mat4,Mat4); Mat2H planar(double radians,double x,double z);
struct Range { double low,high; };
// All parameters are explicit; no actual-machine defaults. Values in mm/rad.
struct Geometry {
 std::optional<Vec3> ex,ez,bAxis,cAxis,b0,arm,workOffset,toolMount,toolLever,deltaB,deltaC;
 std::optional<Mat3> cMount,workMount,toolOrientation;
};
struct AxisMapping { double sign,scale,zero; }; // physical=sign*scale*(command-zero)
struct Limits { Range x,z,b; std::optional<Range> c; }; // physical coordinates; null C means unbounded phase for simulation only
struct Joints { double x{},z{},b{},c{}; };
Joints fromCommands(Joints,const std::array<AxisMapping,4>&); Joints toCommands(Joints,const std::array<AxisMapping,4>&);
struct Pose { Mat3 rotation; Vec3 translation; };
struct State { Pose work,tool,toolInWork,armFrame,cFrame; Vec3 pivotB,pivotC,axisC; };
using Jacobian=std::array<Vec3,4>; // columns; linear then angular (separate)
struct Jacobians { Jacobian position,angular,contact; std::array<Vec3,6> offsets; };
struct Candidate { Joints q; double positionResidual; std::optional<double> normalResidual; }; // unset unless a normal was actually checked
enum class Status { solved,unreachable,singular,continuum,limit,invalid };
struct InverseResult { Status status; std::vector<Candidate> candidates; std::string detail; };
struct Tolerances { double positionMm,normal,axisSin; };
class Model {
public:
 explicit Model(Geometry); // rejects missing, nonfinite, nonunit or improper rotation data
 State forward(Joints,double toolSpin=0) const;
 Jacobians jacobian(Joints,Vec3 targetCenterW) const;
 Vec3 contactResidual(Joints,Vec3 targetCenterW) const;
 InverseResult inverseAtAngles(Vec3 centerW,double b,double c,const Limits&,Tolerances) const;
 // Fixed C; align specified unit normal with machine-space target; select all finite B branches.
 InverseResult inverseFixedC(Vec3 centerW,Vec3 normalW,Vec3 normalM,double c,const Limits&,Tolerances) const;
 // Solve finite C branches using projection invariance. If phase is a continuum, report it, do not guess.
 InverseResult inverseBoth(Vec3 centerW,Vec3 normalW,Vec3 normalM,const Limits&,Tolerances,double phaseReference) const;
private:
 Geometry g_;
};
std::optional<Candidate> nearest(const std::vector<Candidate>&,Joints previous,double angularWeightMm);
Vec3 sphereCenter(Vec3 pointW,Vec3 unitNormalW,double radiusMm,int side);
}
