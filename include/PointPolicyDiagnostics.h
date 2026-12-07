#ifndef ORB_SLAM3_POINT_POLICY_DIAGNOSTICS_H
#define ORB_SLAM3_POINT_POLICY_DIAGNOSTICS_H
#include "Frame.h"
#include "Deep/DynamicDetector.h"
namespace ORB_SLAM3 {
// Diagnostic build AND explicit output directory required. No feature matching,
// state update, point selection, optimization or map mutation happens here.
void PointPolicyDiagnosticDepth(unsigned long frameId, double timestamp, const cv::Mat& depth);
void CapturePointPolicy(const Frame& frame, const char* phase, const char* branch,
    unsigned long sequenceId, long mapId, bool poseReliable, const std::string& poseReason,
    const B2Config& config, const std::vector<YOLOSegInstance>& instances);
}
#endif
