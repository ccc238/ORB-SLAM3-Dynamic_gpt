#include "Stage1Diagnostics.h"
#include "FeaturePolicyEvaluator.h"
#include <iostream>
#include <stdexcept>
using namespace ORB_SLAM3;
void Check(bool condition,const char* reason) {if(!condition) throw std::runtime_error(reason);}
int Run() {
    B4Config temporal;
    Check(temporal.staticEnterCount==6,"B4 default changed");
    Check(!temporal.pendingUseForPose && !temporal.pendingAllowMapCreation &&
        !temporal.dynamicAllowMapCreation,"B4 permissions changed");
    B2Config config; config.backgroundExclusionDilateRadius=1;
    B2Result evidence;
    std::vector<B4StateResult> states;
    const char* names[]={"MEASUREMENT_UNRELIABLE","GEOMETRY_AMBIGUOUS",
        "RELIABLE_STATIC_WAIT","RELIABLE_MOVING_OTHER"};
    for(int i=0;i<4;++i) {
        B2PersonInstance p;
        p.instanceId=p.trackId=i; p.evidenceSufficient=i>0;
        p.geometryFailureReason=i==1 ? AMBIGUOUS_GEOMETRIC_EVIDENCE : GEOM_FAILURE_NONE;
        p.geometryDecision=i==2 ? GEOM_STATIC_CANDIDATE : i==3 ? GEOM_MOVING_CANDIDATE : GEOM_UNRELIABLE;
        Check(std::string(Stage1PendingClass(&p))==names[i],"P partition failure");
        p.mask=cv::Mat::zeros(9,9,CV_8UC1);
        p.mask(cv::Rect(3,3,3,3)).setTo(255);
        evidence.persons.push_back(p);
        B4StateResult s; s.instanceId=s.trackId=i; states.push_back(s);
    }
    Check(std::string(Stage1PendingClass(nullptr))==names[0],"Missing evidence must be unreliable");
    Frame f; f.N=4; f.mnId=7; f.mTimeStamp=1.0;
    f.ResetSemanticMetadata(); f.mbSemanticAnnotated=true;
    f.mvpMapPoints.assign(4,nullptr); f.mvbOutlier.assign(4,false); f.mvDepth.assign(4,2);
    for(int i=0;i<4;++i) {
        f.mvTrackId[i]=f.mvInstanceId[i]=i;
        f.mvSemanticRegion[i]=SemanticRegion::PERSON_INTERIOR;
        f.mvCurrentB4State[i]=TemporalState::PENDING;
    }
    f.mvKeys={cv::KeyPoint(4,4,1),cv::KeyPoint(3,4,1),cv::KeyPoint(2,4,1),cv::KeyPoint(0,0,1)};
    const auto before=ComputeFeaturePolicies(f,FeaturePolicyPhase::MAPPING,true);
    Stage1Evidence(0,0,7,1,states,&evidence,CoarsePoseQuality(),config,temporal);
    Stage1Features(f,"pre_policy",0,0);
    Stage1Features(f,"optimizer_input",0,0);
    Stage1Features(f,"optimizer_result",0,0);
    Stage1Frame(f,7,1,0,0,2,2,false,true,false,KeyFrameDecisionContext());
    Check(before==ComputeFeaturePolicies(f,FeaturePolicyPhase::MAPPING,true),"Diagnostics changed map policy");
    Check(f.mvpMapPoints==std::vector<MapPoint*>(4,nullptr) && !f.mvbOutlier[0],"Diagnostics changed Frame");
    B4TemporalStateMachine machine(temporal);
    B3FusionResult reliable;
    reliable.track_id=0; reliable.fusion_reliable=true;
    reliable.fusion_category=B3_SEM_DYNAMIC_GEOM_STATIC;
    for(int i=1;i<=6;++i) {
        const auto result=machine.Process(i,0.03*i,{reliable},100);
        Check(result[0].state==(i<6 ? B4MotionState::PENDING : B4MotionState::STATIC),
            "Static confirmation count changed");
    }
    std::cout << "Stage1 classification, read-only policy and static-count checks passed\n";
    return 0;
}
int main() {
    try {return Run();}
    catch(const std::exception& e) {std::cerr << e.what() << '\n'; return 1;}
}
