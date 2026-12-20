#include "cnc/kinematics.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>
namespace cnc::kinematics {
Vec3 operator+(Vec3 a,Vec3 b){return {a.x+b.x,a.y+b.y,a.z+b.z};} Vec3 operator-(Vec3 a,Vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};} Vec3 operator*(double s,Vec3 a){return {s*a.x,s*a.y,s*a.z};}
double dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;} Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};} double norm(Vec3 a){return std::hypot(a.x,a.y,a.z);}
static bool finite(Vec3 v){return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z);} static bool finite(Joints q){return std::isfinite(q.x)&&std::isfinite(q.z)&&std::isfinite(q.b)&&std::isfinite(q.c);} static void checkUnit(Vec3 a){if(!finite(a)||std::abs(norm(a)-1)>1e-10)throw std::invalid_argument("expected unit vector");}
Mat3 identity(){return {{{1,0,0},{0,1,0},{0,0,1}}};}
Mat3 transpose(Mat3 a){Mat3 r{};for(int i=0;i<3;i++)for(int j=0;j<3;j++)r[i][j]=a[j][i];return r;}
Mat3 operator*(Mat3 a,Mat3 b){Mat3 r{};for(int i=0;i<3;i++)for(int j=0;j<3;j++)for(int k=0;k<3;k++)r[i][j]+=a[i][k]*b[k][j];return r;}
Vec3 operator*(Mat3 a,Vec3 b){return {dot({a[0][0],a[0][1],a[0][2]},b),dot({a[1][0],a[1][1],a[1][2]},b),dot({a[2][0],a[2][1],a[2][2]},b)};}
Mat3 rotation(Vec3 a,double b){checkUnit(a);if(!std::isfinite(b))throw std::invalid_argument("nonfinite angle");double c=std::cos(b),s=std::sin(b),t=2*std::pow(std::sin(b/2),2);return {{{c+t*a.x*a.x,t*a.x*a.y-s*a.z,t*a.x*a.z+s*a.y},{t*a.y*a.x+s*a.z,c+t*a.y*a.y,t*a.y*a.z-s*a.x},{t*a.z*a.x-s*a.y,t*a.z*a.y+s*a.x,c+t*a.z*a.z}}};}
Mat4 homogeneous(Mat3 r,Vec3 p){return {{{r[0][0],r[0][1],r[0][2],p.x},{r[1][0],r[1][1],r[1][2],p.y},{r[2][0],r[2][1],r[2][2],p.z},{0,0,0,1}}};}
Mat4 multiply(Mat4 a,Mat4 b){Mat4 c{};for(int i=0;i<4;i++)for(int j=0;j<4;j++)for(int k=0;k<4;k++)c[i][j]+=a[i][k]*b[k][j];return c;}
Mat2H planar(double b,double x,double z){return {{{std::cos(b),std::sin(b),x},{-std::sin(b),std::cos(b),z},{0,0,1}}};}
static void checkRotation(Mat3 a){Vec3 x{a[0][0],a[1][0],a[2][0]},y{a[0][1],a[1][1],a[2][1]},z{a[0][2],a[1][2],a[2][2]};checkUnit(x);checkUnit(y);checkUnit(z);if(norm(cross(x,y)-z)>1e-10||std::abs(dot(x,y))>1e-10)throw std::invalid_argument("improper rotation");}
Model::Model(Geometry g):g_(g){for(auto p:{&g_.ex,&g_.ez,&g_.bAxis,&g_.cAxis,&g_.b0,&g_.arm,&g_.workOffset,&g_.toolMount,&g_.toolLever,&g_.deltaB,&g_.deltaC})if(!*p||!finite(**p))throw std::invalid_argument("missing/nonfinite geometry; no implicit zero offset");for(auto p:{&g_.ex,&g_.ez,&g_.bAxis,&g_.cAxis})checkUnit(**p);for(auto p:{&g_.cMount,&g_.workMount,&g_.toolOrientation}){if(!*p)throw std::invalid_argument("missing installation rotation");checkRotation(**p);}}
static Joints mapped(Joints q,const std::array<AxisMapping,4>& a,bool inverse){if(!finite(q))throw std::invalid_argument("nonfinite joint");double v[]={q.x,q.z,q.b,q.c};for(int i=0;i<4;i++){auto m=a[i];if((m.sign!=1&&m.sign!=-1)||!(m.scale>0)||!std::isfinite(m.scale)||!std::isfinite(m.zero))throw std::invalid_argument("invalid mapping");v[i]=inverse?m.zero+v[i]/(m.sign*m.scale):m.sign*m.scale*(v[i]-m.zero);if(!std::isfinite(v[i]))throw std::invalid_argument("mapping overflow");}return {v[0],v[1],v[2],v[3]};}
Joints fromCommands(Joints q,const std::array<AxisMapping,4>& a){return mapped(q,a,false);} Joints toCommands(Joints q,const std::array<AxisMapping,4>& a){return mapped(q,a,true);}
State Model::forward(Joints q,double spin)const{if(!finite(q))throw std::invalid_argument("nonfinite joints");auto& g=g_;auto B=rotation(*g.bAxis,q.b),C=rotation(*g.cAxis,q.c),Q=B**g.cMount;Vec3 base=*g.b0+q.x**g.ex,ob=base+*g.deltaB,armOrigin=ob-B**g.deltaB,cNom=armOrigin+B**g.arm,oc=cNom+Q**g.deltaC;auto R=Q*C**g.workMount;Vec3 w=oc+Q*C*(*g.workOffset-*g.deltaC);Vec3 t=*g.toolMount+q.z**g.ez+*g.toolOrientation**g.toolLever;auto Rt=*g.toolOrientation*rotation({0,0,1},spin);auto Ri=transpose(R);return {{R,w},{Rt,t},{Ri*Rt,Ri*(t-w)},{B,armOrigin},{Q,cNom},ob,oc,Q**g.cAxis};}
Vec3 Model::contactResidual(Joints q,Vec3 h)const{auto s=forward(q);return s.tool.translation-s.work.translation-s.work.rotation*h;}
Jacobians Model::jacobian(Joints q,Vec3 h)const{auto s=forward(q);auto& g=g_;auto Ri=transpose(s.work.rotation);auto T=s.tool.translation,H=s.work.translation+s.work.rotation*h;Jacobians j{};Vec3 b=*g.bAxis,c=s.axisC;Vec3 ex=-1**g.ex,ez=*g.ez; j.position={Ri*ex,Ri*ez,Ri*(-1*cross(b,T-s.pivotB)),Ri*(-1*cross(c,T-s.pivotC))};j.angular={Vec3{},Vec3{},Ri*(-1*b),Ri*(-1*c)};j.contact={ex,ez,-1*cross(b,H-s.pivotB),-1*cross(c,H-s.pivotC)};auto B=rotation(b,q.b),C=rotation(*g.cAxis,q.c),Q=B**g.cMount;for(int i=0;i<3;i++){Vec3 e{double(i==0),double(i==1),double(i==2)};j.offsets[i]=B*e-e;j.offsets[i+3]=Q*(C*e-e);}return j;}
static bool rangeValid(Range r){return std::isfinite(r.low)&&std::isfinite(r.high)&&r.low<=r.high;}static bool in(double x,Range r){return x>=r.low&&x<=r.high;}static bool valid(Limits l,Tolerances t){return rangeValid(l.x)&&rangeValid(l.z)&&rangeValid(l.b)&&(!l.c||rangeValid(*l.c))&&std::isfinite(t.positionMm)&&t.positionMm>0&&std::isfinite(t.normal)&&t.normal>0&&t.normal<1&&std::isfinite(t.axisSin)&&t.axisSin>0&&t.axisSin<1;}
static InverseResult result(Status s,std::string detail){return {s,{},std::move(detail)};}
InverseResult Model::inverseAtAngles(Vec3 h,double b,double c,const Limits& l,Tolerances t)const{if(!finite(h)||!std::isfinite(b)||!std::isfinite(c)||!valid(l,t))return result(Status::invalid,"nonfinite input or invalid tolerances/limits");if(!in(b,l.b)||(l.c&&!in(c,*l.c)))return result(Status::limit,"rotary limit");Joints q{0,0,b,c};Vec3 U=*g_.ex,V=-1**g_.ez,N=cross(U,V),D=contactResidual(q,h);double n=norm(N);if(n<=t.axisSin)return result(Status::singular,"translation axes nearly parallel");double d=dot(N,N);q.x=dot(cross(D,V),N)/d;q.z=dot(cross(U,D),N)/d;if(!finite(q))return result(Status::invalid,"inverse overflow");double e=norm(contactResidual(q,h));if(!(e<=t.positionMm))return result(Status::unreachable,"out-of-plane residual");if(!in(q.x,l.x)||!in(q.z,l.z))return result(Status::limit,"linear limit");return {Status::solved,{{q,e,std::nullopt}},"fixed rotary angles: normal NOT checked"};}
// Enumerate bounded periods; deliberately refuse extremely broad bounds instead of unbounded allocation.
static std::vector<double> branches(double base,Range r){double a=std::ceil((r.low-base)/(2*pi)),b=std::floor((r.high-base)/(2*pi));if(!std::isfinite(a)||!std::isfinite(b)||std::abs(a)>1e12||std::abs(b)>1e12||b-a>10000)throw std::invalid_argument("unreasonable angular range");std::vector<double> v;for(double k=a;k<=b;k+=1){double q=base+2*pi*k;if(in(q,r))v.push_back(q);}return v;}
// For A*cos(angle)+B*sin(angle)=D, enumerate all roots in a bounded range.
// Degenerate free angles must NOT be reported as finite roots.
static std::vector<double> rootsInRange(double A,double B,double D,
                                        Range range,double tol,bool& freeAngle){
    freeAngle=false;
    const double r=std::hypot(A,B);
    if(r<=tol){freeAngle=std::abs(D)<=tol;return {};}
    if(std::abs(D)>r+tol)return {};
    const double center=std::atan2(B,A);
    const double half=std::acos(std::clamp(D/r,-1.,1.));
    std::vector<double> out=branches(center+half,range);
    auto other=branches(center-half,range);
    out.insert(out.end(),other.begin(),other.end());
    std::sort(out.begin(),out.end());
    out.erase(std::unique(out.begin(),out.end(),[](double l,double r){
        return std::abs(l-r)<1e-12;
    }),out.end());
    return out;
}

InverseResult Model::inverseFixedC(Vec3 h,Vec3 nw,Vec3 nm,double c,
                                   const Limits& l,Tolerances t)const{
    if(!valid(l,t)||!finite(h)||!std::isfinite(c))
        return result(Status::invalid,"invalid input");
    try{
        checkUnit(nw);checkUnit(nm);
        if(l.c&&!in(c,*l.c))return result(Status::limit,"C limit");
        Vec3 u=*g_.bAxis;
        Vec3 a=*g_.cMount*rotation(*g_.cAxis,c)**g_.workMount*nw;
        Vec3 v=a-dot(u,a)*u,w=nm-dot(u,nm)*u;
        if(std::abs(dot(u,a)-dot(u,nm))>t.normal)
            return result(Status::unreachable,"normal projection mismatch");
        std::vector<double> bs;
        if(norm(v)<=t.axisSin||norm(w)<=t.axisSin){
            if(norm(v)>t.axisSin||norm(w)>t.axisSin)
                return result(Status::unreachable,"normal transverse mismatch");
            // Normal is invariant under B. The POSITION constraint may still
            // determine finitely many B roots. X and Z are not arbitrary 3D translations.
            Vec3 U=*g_.ex,V=-1**g_.ez,N=cross(U,V);
            if(norm(N)<=t.axisSin)
                return result(Status::singular,"X and Z axes nearly collinear");
            N=(1/norm(N))*N;
            const auto C=rotation(*g_.cAxis,c);
            const Vec3 armEffective=*g_.arm-*g_.deltaB+
                *g_.cMount*(*g_.deltaC+C*(*g_.workOffset+*g_.workMount*h-*g_.deltaC));
            const Vec3 d=*g_.toolMount+*g_.toolOrientation**g_.toolLever-
                *g_.b0-*g_.deltaB;
            const Vec3 p=dot(u,armEffective)*u,perp=armEffective-p;
            const double A=dot(N,perp),B=dot(N,cross(u,perp)),D=dot(N,d-p);
            bool freeAngle=false;
            bs=rootsInRange(A,B,D,l.b,t.positionMm,freeAngle);
            if(freeAngle)
                return result(Status::singular,
                    "B unconstrained by normal and out-of-plane position; choose explicit B and verify limits");
            if(bs.empty())
                return result(Status::unreachable,"no finite B satisfies out-of-plane position");
        } else {
            const double b0=std::atan2(dot(u,cross(v,w)),dot(v,w));
            bs=branches(b0,l.b);
            if(bs.empty())return result(Status::limit,"no B branch within limits");
        }
        InverseResult out=result(Status::unreachable,"no feasible finite B branch");
        for(double b:bs){
            const double ne=norm(rotation(u,b)*a-nm);
            if(ne>t.normal)continue;
            auto r=inverseAtAngles(h,b,c,l,t);
            if(r.status==Status::solved){
                r.candidates[0].normalResidual=ne;
                out.candidates.push_back(r.candidates[0]);
            } else if(out.candidates.empty()){
                out.status=r.status;out.detail=r.detail;
            }
        }
        if(!out.candidates.empty()){
            out.status=Status::solved;
            out.detail="finite B branches validated with complete normal and position";
        }
        return out;
    }catch(const std::invalid_argument&e){return result(Status::invalid,e.what());}
}

InverseResult Model::inverseBoth(Vec3 h,Vec3 nw,Vec3 nm,const Limits& l,
                                 Tolerances t,double ref)const{
    if(!valid(l,t)||!finite(h)||!std::isfinite(ref))
        return result(Status::invalid,"invalid input");
    try{
        checkUnit(nw);checkUnit(nm);
        const Vec3 u=*g_.cAxis,m=transpose(*g_.cMount)**g_.bAxis;
        const Vec3 d=*g_.workMount*nw,p=dot(u,d)*u,v=d-p;
        const double A=dot(m,v),B=dot(m,cross(u,v));
        const double D=dot(*g_.bAxis,nm)-dot(m,p);
        const double R=std::hypot(A,B);
        if(R<=t.axisSin){
            if(std::abs(D)>t.normal)
                return result(Status::unreachable,"C-independent normal projection mismatched");
            // Only the invariant-normal case has a verified closed form fallback.
            // Other coupled degeneracies require verified interval root isolation;
            // DO NOT claim there is a continuum just from the projected normal.
            if(norm(v)>t.axisSin)
                return result(Status::singular,
                    "coupled B/C degeneracy unresolved: no unverified candidate issued");
            const Vec3 bAxis=*g_.bAxis;
            const Vec3 a=*g_.cMount*d;
            const Vec3 vv=a-dot(bAxis,a)*bAxis,ww=nm-dot(bAxis,nm)*bAxis;
            if(std::abs(dot(bAxis,a)-dot(bAxis,nm))>t.normal)
                return result(Status::unreachable,"invariant C normal cannot match target");
            if(norm(vv)<=t.axisSin||norm(ww)<=t.axisSin){
                if(norm(vv)>t.axisSin||norm(ww)>t.axisSin)
                    return result(Status::unreachable,"normal transverse mismatch");
                return result(Status::singular,
                    "both B and C normal constraints degenerate: coupled location not certified");
            }
            const double b0=std::atan2(dot(bAxis,cross(vv,ww)),dot(vv,ww));
            auto bs=branches(b0,l.b);
            if(bs.empty())return result(Status::limit,"B branch outside range");
            Vec3 N=cross(*g_.ex,-1**g_.ez);
            if(norm(N)<=t.axisSin)
                return result(Status::singular,"linear axes nearly collinear");
            N=(1/norm(N))*N;
            InverseResult out=result(Status::unreachable,"no feasible finite B/C branch");
            bool unresolved=false;
            for(double b:bs){
                const auto RB=rotation(bAxis,b);
                if(norm(RB*a-nm)>t.normal)continue;
                const Mat3 S=RB**g_.cMount;
                const Vec3 vec=*g_.workOffset+*g_.workMount*h-*g_.deltaC;
                const Vec3 par=dot(u,vec)*u,perp=vec-par;
                const Vec3 d0=*g_.toolMount+*g_.toolOrientation**g_.toolLever-
                    *g_.b0-*g_.deltaB-RB*(*g_.arm-*g_.deltaB+*g_.cMount**g_.deltaC);
                const double aa=dot(N,S*perp),bb=dot(N,S*cross(u,perp));
                const double dd=dot(N,d0-S*par);
                bool freeAngle=false;
                // When C has no true mechanical bound, only the two roots
                // nearest ref are returned, not a claim about all periods.
                const Range phases=l.c?*l.c:Range{ref-pi,ref+pi};
                const auto cs=rootsInRange(aa,bb,dd,phases,t.positionMm,freeAngle);
                if(freeAngle){unresolved=true;continue;}
                for(double c:cs){
                    const auto r=inverseAtAngles(h,b,c,l,t);
                    if(r.status!=Status::solved)continue;
                    const double ne=norm(RB**g_.cMount*rotation(u,c)*d-nm);
                    if(ne>t.normal)continue;
                    auto cand=r.candidates.at(0);cand.normalResidual=ne;
                    out.candidates.push_back(cand);
                }
            }
            if(unresolved)
                return result(Status::singular,
                    "C unobservable from full local constraints: phase not certified");
            if(!out.candidates.empty()){
                out.status=Status::solved;
                out.detail="invariant-C-normal: finite position-constrained B/C branches";
            }
            return out;
        }
        if(std::abs(D)>R+t.normal)
            return result(Status::unreachable,"no real C normal-projection branch");
        const double base=std::atan2(B,A),alpha=std::acos(std::clamp(D/R,-1.,1.));
        std::vector<double> cs;
        for(double c:{base+alpha,base-alpha}){
            if(l.c){auto br=branches(c,*l.c);cs.insert(cs.end(),br.begin(),br.end());}
            else cs.push_back(c+2*pi*std::round((ref-c)/(2*pi)));
        }
        std::sort(cs.begin(),cs.end());
        cs.erase(std::unique(cs.begin(),cs.end(),[](double x,double y){
            return std::abs(x-y)<1e-12;
        }),cs.end());
        if(cs.empty())return result(Status::limit,"no C branch");
        InverseResult out=result(Status::unreachable,"no feasible finite B/C branches");
        bool unresolved=false;
        for(double c:cs){
            auto r=inverseFixedC(h,nw,nm,c,l,t);
            if(r.status==Status::continuum||r.status==Status::singular)
                unresolved=true;
            else if(r.status!=Status::solved&&out.candidates.empty()){
                out.status=r.status;out.detail=r.detail;
            }
            out.candidates.insert(out.candidates.end(),r.candidates.begin(),r.candidates.end());
        }
        if(unresolved){
            out.status=Status::singular;
            out.detail="unresolved B/C branch: solutions are not certified complete";
        }else if(!out.candidates.empty()){
            out.status=Status::solved;
            out.detail="finite C/B candidates";
        }
        return out;
    }catch(const std::invalid_argument&e){return result(Status::invalid,e.what());}
}
std::optional<Candidate> nearest(const std::vector<Candidate>& a,Joints prev,double w){if(!finite(prev)||!std::isfinite(w)||!(w>0))throw std::invalid_argument("invalid branch metric");std::optional<Candidate> out;double best=std::numeric_limits<double>::infinity();for(auto c:a){if(!finite(c.q))throw std::invalid_argument("invalid candidate");double d=std::hypot(std::hypot(c.q.x-prev.x,c.q.z-prev.z),w*std::hypot(c.q.b-prev.b,c.q.c-prev.c));if(d<best){best=d;out=c;}}return out;}
Vec3 sphereCenter(Vec3 p,Vec3 n,double r,int side){checkUnit(n);if(!finite(p)||!std::isfinite(r)||r<=0||(side!=1&&side!=-1))throw std::invalid_argument("invalid contact geometry");return p+(side*r)*n;}
}
