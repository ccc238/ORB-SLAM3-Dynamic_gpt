#ifndef ORB_SLAM3_STAGE2_CONFIG_H
#define ORB_SLAM3_STAGE2_CONFIG_H
#include <cmath>
#include <stdexcept>
namespace ORB_SLAM3 {
struct Stage2Config {
    bool backgroundRetry=false, mapPointSupport=false, depthRecovery=false;
    bool referenceGuard=false, pairGuard=false, record=false;
    float retryRadius=30, descriptorRatio=.70f;
    int maxHamming=50, minMapObservations=3;
    float recoveryAbsolute=.03f, recoveryRelative=.01f;
    float maxReferenceMedian=.05f, maxReferenceSigma=.05f, maxReferenceP95=.15f;
    float maxReferenceTailFraction=.20f, referenceTailMeters=.10f;
    float minReferenceCoverage=.25f;
    double maxPairGapSeconds=.10;
    bool Any() const {return backgroundRetry||mapPointSupport||depthRecovery||referenceGuard||pairGuard||record;}
    bool ChangesBehavior() const {return backgroundRetry||mapPointSupport||depthRecovery||referenceGuard||pairGuard;}
};
inline void ValidateStage2(const Stage2Config& c) {
    if(!std::isfinite(c.retryRadius)||c.retryRadius<=0||c.retryRadius>60||
       !std::isfinite(c.descriptorRatio)||c.descriptorRatio<=0||c.descriptorRatio>=1||
       c.maxHamming<0||c.maxHamming>100||c.minMapObservations<3||
       !std::isfinite(c.recoveryAbsolute)||c.recoveryAbsolute<=0||
       !std::isfinite(c.recoveryRelative)||c.recoveryRelative<0||
       !std::isfinite(c.maxReferenceMedian)||c.maxReferenceMedian<=0||
       !std::isfinite(c.maxReferenceSigma)||c.maxReferenceSigma<=0||
       !std::isfinite(c.maxReferenceP95)||c.maxReferenceP95<=0||
       !std::isfinite(c.referenceTailMeters)||c.referenceTailMeters<=0||
       !std::isfinite(c.maxReferenceTailFraction)||c.maxReferenceTailFraction<0||c.maxReferenceTailFraction>1||
       !std::isfinite(c.minReferenceCoverage)||c.minReferenceCoverage<=0||c.minReferenceCoverage>1||
       !std::isfinite(c.maxPairGapSeconds)||c.maxPairGapSeconds<=0||c.maxPairGapSeconds>.20)
        throw std::runtime_error("Invalid Stage2 background support configuration");
    if(c.depthRecovery && !c.referenceGuard)
        throw std::runtime_error("Stage2.DepthRecovery requires Stage2.ReferenceGuard.Enable");
}
}
#endif
