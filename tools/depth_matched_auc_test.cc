#include "DepthMatchedAuc.h"
#include <iostream>
using namespace ORB_SLAM3;
static void Check(bool value,const char* message) { if(!value) throw std::runtime_error(message); }
int main() {
    try {
        DepthMatchedAucConfig c;c.minLocalBackground=2;c.minEffectiveBackground=2;
        std::vector<DepthResidual> bg={{2,.01},{2,.01},{2,.01},{2,.01}};
        auto r=ComputeDepthMatchedAuc({{2,.01},{2,.01}},bg,c);
        Check(r.reliable && std::abs(r.auc-.5)<1e-12 && std::abs(r.delta)<1e-12,"Tie ranks");
        r=ComputeDepthMatchedAuc({{2,.03},{2,.03}},bg,c);
        Check(r.reliable && r.auc==1 && std::abs(r.delta-.02)<1e-12,"Moving magnitude");
        r=ComputeDepthMatchedAuc({{2,.001}},bg,c);
        Check(r.auc==0 && r.delta<0,"Signed delta lost");
        r=ComputeDepthMatchedAuc({{2,.01},{3,.01}},bg,c);
        Check(!r.reliable && r.coverage==.5,"Depth coverage gate");
        std::vector<DepthResidual> mixed={{2,.01},{2,.01},{2.4,.5},{2.4,.5}};
        r=ComputeDepthMatchedAuc({{2,.02}},mixed,c);
        Check(r.reliable && r.auc==1 && std::abs(r.delta-.01)<1e-12,"Distant depth contaminated ranks");
        std::vector<DepthResidual> repeated(100,{2,.02});
        r=ComputeDepthMatchedAuc(repeated,bg,c);
        Check(r.uniqueBackground==4 && std::abs(r.effectiveBackground-4)<1e-9,"Background reuse inflated ESS");
        c.minEffectiveBackground=5;
        Check(!ComputeDepthMatchedAuc(repeated,bg,c).reliable,"ESS gate bypassed");
        c.minEffectiveBackground=2;
        r=ComputeDepthMatchedAuc({{2,std::numeric_limits<double>::quiet_NaN()}},bg,c);
        Check(!r.reliable,"Nonfinite sample accepted");
        Check(!c.Calibrated(),"Defaults invent static baseline");
        std::cout<<"PASS depth matching, ties, signed magnitude, coverage, background reuse, ESS, numerics\n";
    } catch(const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
}
