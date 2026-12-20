// Access private time-law helpers without adding a public API.
#include "../src/trajectory.cpp"
#include <iostream>
using namespace project_a;
void check(bool pass){if(!pass)throw std::runtime_error("boundary assertion failed");}
int main(int argc,char** argv){
    check(argc==2);
    Config c=loadConfig(argv[1]);
    c.sample_period_s=1.;
    auto rejects=[&](double duration){
        try{(void)checkedIntervals(c,duration);}catch(const std::runtime_error&){return true;}
        return false;
    };
    check(checkedIntervals(c,249999)==250000 && checkedIntervals(c,250000)==250000);
    check(rejects(250001)&&rejects(std::numeric_limits<double>::infinity())&&rejects(1e100));
    c.max_trajectory_segments=249999;check(rejects(249999));
    c.xzb_candidate=false;c.max_trajectory_segments=2000000;
    check(checkedIntervals(c,2000000)==2000000&&rejects(2000001));
    for(double d:{.5, std::nextafter(1.,0.),1.,std::nextafter(1.,2.),2.}){
        ScalarLaw law;law.initialize(d,1.,1.);
        check(law.triangular==(d<=1.));
        check(law.peak==std::min(1.,std::sqrt(d)));
        double x,v,a;
        for(double t:{law.t_accel,law.t_accel+law.t_cruise}){
            law.at(t,x,v,a);check(std::abs(v-law.peak)<1e-14);
            check(a==((t<law.t_accel+law.t_cruise-1e-12)?0.:-1.));
            double left,right;
            law.at(t-1e-9,left,v,a);law.at(t+1e-9,right,v,a);
            check(left<=x&&right>=x&&right-left<2.1e-9);
        }
        law.at(0,x,v,a);check(!x&&!v&&a==1);
        law.at(law.duration,x,v,a);check(x==d&&!v&&!a);
    }
    std::cout<<"PASS grid bytes/point "<<sizeof(PathDerivatives)<<" and triangular/trapezoidal boundaries\n";
}
