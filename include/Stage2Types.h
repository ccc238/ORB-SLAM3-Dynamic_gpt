#ifndef ORB_SLAM3_STAGE2_TYPES_H
#define ORB_SLAM3_STAGE2_TYPES_H
#include <opencv2/core.hpp>
#include <string>
#include <vector>
namespace ORB_SLAM3 {
struct Stage2SupportStats {
    int seeds=0, projected=0, comparisons=0, retryAccepted=0;
    int sensorMatches=0, mapOnlyMatches=0, sensorSamples=0, mapOnlySamples=0;
    int sentinelInliers=0, depthAttempted=0, depthRecovered=0;
    int depthMissing=0, depthSparse=0, depthEdge=0, depthMask=0, depthInconsistent=0;
    double retryMs=0;
};
struct Stage2ReferenceObservation {
    unsigned long mapPointId=0;
    cv::Point2f previousPixel,currentPixel;
    float previousDepth=0,currentDepth=0;
    cv::Vec3f residual;
    float norm=0;
    int cell=-1, depthBin=-1;
};
struct Stage2PairDiagnostics {
    bool available=false,currentReliable=false,previousReliable=false,consecutive=false;
    bool referenceAccepted=false;
    long previousFrame=-1;
    double previousTimestamp=0,dt=0;
    int duplicatePrevious=0,duplicateCurrent=0,referenceCount=0,referenceCells=0,referenceBins=0;
    float median=-1,sigma=-1,p95=-1,tailFraction=-1,coverage=0;
    std::string pairReason="NOT_EVALUATED",referenceReason="NOT_EVALUATED";
    std::vector<Stage2ReferenceObservation> observations;
};
}
#endif
