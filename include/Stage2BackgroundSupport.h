#ifndef ORB_SLAM3_STAGE2_BACKGROUND_SUPPORT_H
#define ORB_SLAM3_STAGE2_BACKGROUND_SUPPORT_H
#include "Frame.h"
#include "Deep/Stage2Config.h"
#include "Deep/B2ReliabilityConfig.h"
#include "Stage2Types.h"
namespace ORB_SLAM3 {
int RetryStage2Background(Frame& current,const Frame& previous,const cv::Mat& excluded,
    const Stage2Config& config,Stage2SupportStats& stats);
// For 2D pose quality only: no depth is invented and no Frame depth is written.
bool Stage2MapSupport(bool sensorValid,int mapObservations,bool bad,
    const Stage2Config& config);
float RecoverStage2BackgroundDepth(const cv::Mat& depth,const cv::Mat& excluded,
    const cv::Point2f& pixel,float predictedDepth,float reprojection,
    float minDepth,float maxDepth,const B2ReliabilityConfig& quality,
    const Stage2Config& config,Stage2SupportStats& stats);
const char* Stage2PairReason(bool currentReliable,bool previousReliable,bool consecutive,
    double dt,const Stage2Config& config);
}
#endif
