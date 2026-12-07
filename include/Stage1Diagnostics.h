#ifndef ORB_SLAM3_STAGE1_DIAGNOSTICS_H
#define ORB_SLAM3_STAGE1_DIAGNOSTICS_H
#include "B2MotionEvidence.h"
#include "B4TemporalStateMachine.h"
#include "CoarsePoseQuality.h"
#include "Frame.h"
#include "KeyFrameDecisionGuard.h"
namespace ORB_SLAM3 {
// Sidecar only: const inputs, no retained SLAM pointers and no policy writes.
const char* Stage1PendingClass(const B2PersonInstance* evidence);
void Stage1Evidence(unsigned long sequence, long map, long frame, double timestamp,
    const std::vector<B4StateResult>& states, const B2Result* evidence,
    const CoarsePoseQuality& quality, const B2Config& config, const B4Config& temporal);
void Stage1Features(const Frame& frame, const char* stage, unsigned long sequence, long map);
void Stage1Frame(const Frame& frame, long acquisitionFrame, double timestamp,
    unsigned long sequence, long map, int incomingState, int state, bool relocalized,
    bool optimizerExecuted, bool fineFailed, const KeyFrameDecisionContext& keyframe, bool stage2Active=false);
void Stage2CoarseSnapshot(const Frame& frame,bool before,unsigned long sequence,long map);
void Stage2Diagnostics(unsigned long sequence,long map,long frame,double timestamp,
    const Stage2SupportStats& support,const Stage2PairDiagnostics& pair,const Stage2Config& config);
}
#endif
