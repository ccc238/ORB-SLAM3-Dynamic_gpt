#include "Stage2BackgroundSupport.h"
#include "B2MotionEvidence.h"
#include "B4TemporalStateMachine.h"
#include "CoarsePoseQuality.h"
#include "Stage1Diagnostics.h"
#include "ORBextractor.h"
#include "Pinhole.h"
#include "MapPoint.h"
#include "Map.h"
#include <iostream>
#include <stdexcept>
using namespace ORB_SLAM3;
void Require(bool c,const char* text) {if(!c) throw std::runtime_error(text);}
B2CandidateFrame Evidence(long id,int count=60) {
    B2CandidateFrame f;f.frameId=id;f.timestamp=id/30.;f.imageSize={320,240};
    f.poseValid=true;f.poseSource="coarse";f.Tcw=Sophus::SE3f();
    B2PersonInstance p;p.instanceId=0;p.trackId=10;p.classId=0;
    p.boundingBox={100,100,140,40};p.mask=cv::Mat::zeros(f.imageSize,CV_8U);p.mask(p.boundingBox).setTo(255);
    p.association.evaluated=true;p.association.allowStateInheritance=p.association.allowGeometryPair=true;
    p.association.associationStatus=AssociationStatus::CONTINUOUS_CONFIRMED;
    p.association.trackId=10;p.association.instanceId=0;
    p.association.previousMatchedFrame=id-1;p.association.previousMatchedTimestamp=(id-1)/30.;
    cv::RNG rng(1234);
    for(int i=0;i<12;++i) {
        B2CandidateFeature q;q.candidateId=i;q.instanceId=0;
        q.keypoint=cv::KeyPoint(110+i*8,120,7);q.depthValid=true;q.depthStatus=DEPTH_VALID;q.depthMeters=2;
        q.depthQualityChecked=true;q.depthFailureReason="OK";
        q.descriptor=cv::Mat(1,32,CV_8U);rng.fill(q.descriptor,cv::RNG::UNIFORM,0,256);p.features.push_back(q);
    }
    f.persons.push_back(p);
    const int ys[]={10,40,70,170,200,230};
    for(int i=0;i<count;++i) {
        B2BackgroundObservation o;o.mapPointId=i;o.depthMeters=2;
        o.pixel={float(10+(i%10)*30),float(ys[(i/10)%6])};f.backgroundObservations.push_back(o);
    }
    return f;
}
int Run() {
    Stage2Config disabled;
    Require(!disabled.Any(),"Stage2 must default off");
    Require(!Stage2MapSupport(false,10,false,disabled),"Missing depth changed the default coarse gate");
    auto enabled=disabled;enabled.mapPointSupport=true;
    Require(Stage2MapSupport(false,3,false,enabled),"Persistent map support rejected");
    Require(!Stage2MapSupport(false,2,false,enabled)&&!Stage2MapSupport(false,3,true,enabled),"Weak/bad map accepted");
    Require(Stage2MapSupport(true,1,false,disabled),"Legacy valid sensor support changed");
    Require(std::string(Stage2PairReason(true,false,true,.03,enabled))=="PREVIOUS_WEAK_RECOVERY_TAIL","Recovery tail hidden");
    Require(std::string(Stage2PairReason(false,true,true,.03,enabled))=="CURRENT_WEAK","Weak current borrowed old pose");
    Require(std::string(Stage2PairReason(true,true,true,.11,enabled))=="GAP_EXCEEDED","Long pair accepted");
    cv::Mat depth(9,9,CV_32F,cv::Scalar(2)),excluded=cv::Mat::zeros(9,9,CV_8U);
    B2ReliabilityConfig reliability;Stage2SupportStats stats;
    auto recover=[&](float z=2){return RecoverStage2BackgroundDepth(depth,excluded,{4,4},z,1,.3,5,reliability,enabled,stats);};
    depth.at<float>(4,4)=0;
    Require(recover()==2,"Sufficient flat real depth neighbors rejected");
    depth.setTo(0);Require(recover()<0,"Empty neighborhood invented depth");
    depth.setTo(2);depth.col(5).setTo(3);Require(recover()<0,"Depth edge accepted");
    depth.setTo(2);excluded.at<uchar>(3,3)=255;Require(recover()<0,"Mask crossed during recovery");
    excluded.setTo(0);Require(recover(3)<0,"Map inconsistency accepted");
    B2Config c;c.saveCsv=false;c.debugEnable=false;c.geometryDecisionEnable=true;
    c.minMatchedFeatures=10;c.reliability.enable=true;
    auto process=[&](B2Config config,const B2CandidateFrame& previous,const B2CandidateFrame& current) {
        B2MotionEvidence engine(config);
        engine.SetCameraCalibration((cv::Mat_<float>(3,3)<<100,0,160,0,100,120,0,0,1));
        return engine.Process(&previous,current,current.Tcw*previous.Tcw.inverse(),current.poseValid);
    };
    auto previous=Evidence(0),current=Evidence(1);
    const auto baseline=process(c,previous,current);
    Require(baseline.persons[0].geometryDecision==GEOM_STATIC_CANDIDATE,"Baseline fixture invalid");
    c.stage2.record=true;
    const auto observe=process(c,previous,current);
    Require(observe.persons[0].geometryDecision==baseline.persons[0].geometryDecision &&
        observe.persons[0].backgroundSampleCount==baseline.persons[0].backgroundSampleCount &&
        observe.persons[0].normalizedR3DMedian==baseline.persons[0].normalizedR3DMedian,"Record-only changed evidence");
    c.stage2.referenceGuard=true;c.stage2.pairGuard=true;
    auto invalid=c.stage2;invalid.depthRecovery=true;invalid.referenceGuard=false;
    bool rejected=false;try{ValidateStage2(invalid);}catch(const std::runtime_error&){rejected=true;}
    Require(rejected,"Recovery without reference guard accepted");
    auto good=process(c,previous,current);
    Require(good.stage2.referenceAccepted && good.persons[0].geometryDecision==GEOM_STATIC_CANDIDATE,"Good 60-point reference rejected");
    Stage2Diagnostics(0,0,1,current.timestamp,stats,good.stage2,c.stage2);
    Frame logged;logged.mnId=1;logged.mTimeStamp=current.timestamp;
    Stage1Frame(logged,1,current.timestamp,0,0,2,2,false,true,false,KeyFrameDecisionContext(),true);
    auto low=Evidence(1,44);auto insufficient=process(c,previous,low);
    Require(!insufficient.stage2.referenceAccepted && insufficient.persons[0].geometryDecision==GEOM_UNRELIABLE &&
        insufficient.persons[0].geometryFailureReason==INSUFFICIENT_BACKGROUND_REFERENCE,"44 points became a reliable reference");
    for(auto& o:low.backgroundObservations) o.depthMeters=2.2;
    auto high44=process(c,previous,low);
    Require(high44.stage2.median>.1 && !high44.stage2.referenceAccepted,"44-point high residual hidden");
    for(auto& o:current.backgroundObservations) o.depthMeters=2.2;
    auto high60=process(c,previous,current);
    Require(high60.stage2.median>.1 && high60.persons[0].geometryDecision==GEOM_UNRELIABLE &&
        high60.persons[0].geometryFailureReason==BACKGROUND_REFERENCE_UNSTABLE,"High residual passed through large normalization scale");
    auto auc=c;auc.geometryDecisionMethod="depth_matched_auc";auc.auc.maxDepthDifference=.5;
    auc.auc.staticAuc=.6;auc.auc.movingAuc=.9;auc.auc.staticDelta=.01;auc.auc.movingDelta=.05;
    auto aucHigh=process(auc,previous,current);
    Require(aucHigh.persons[0].geometryDecision==GEOM_UNRELIABLE &&
        aucHigh.persons[0].geometryFailureReason==BACKGROUND_REFERENCE_UNSTABLE,"AUC bypassed the reference guard");
    auto threshold=c;threshold.minBackgroundSamples=30;rejected=false;
    try{B2MotionEvidence invalidEngine(threshold);}catch(const std::runtime_error&){rejected=true;}
    Require(rejected,"Stage2 silently accepted a 30-point global threshold");
    current=Evidence(1);current.backgroundObservations.push_back(current.backgroundObservations[0]);
    auto duplicate=process(c,previous,current);
    Require(duplicate.stage2.referenceCount==59 && duplicate.stage2.duplicateCurrent==1,"Duplicate current identity counted");
    previous.backgroundObservations.push_back(previous.backgroundObservations[0]);current=Evidence(1);
    duplicate=process(c,previous,current);
    Require(duplicate.stage2.referenceCount==59 && duplicate.stage2.duplicatePrevious==1,"Duplicate previous identity counted");
    previous=Evidence(0);previous.poseValid=false;
    auto weak=process(c,previous,current);
    Require(weak.persons[0].geometryDecision==GEOM_UNRELIABLE &&
        weak.stage2.pairReason=="PREVIOUS_WEAK_RECOVERY_TAIL","Previous weak pose was trusted");
    previous=Evidence(0);current.timestamp=.15;current.persons[0].association.previousMatchedTimestamp=0;
    auto gap=process(c,previous,current);
    Require(gap.persons[0].geometryFailureReason==POSE_PAIR_GAP,"Long reliable pair did not freeze");
    // Actual projection supplement: an existing background MP is reused,
    // while destination P/boundary/existing associations stay untouched.
    cv::Mat gray(240,320,CV_8U),sensor(240,320,CV_32F,cv::Scalar(2));cv::randu(gray,0,255);
    ORBextractor extractor(300,1.2f,4,20,7);Pinhole camera({250,250,160,120});
    cv::Mat K=(cv::Mat_<float>(3,3)<<250,0,160,0,250,120,0,0,1),dist=cv::Mat::zeros(4,1,CV_32F);
    Frame f(gray,sensor,0,&extractor,nullptr,K,dist,25,4,&camera);f.SetPose(Sophus::SE3f());
    Require(f.N>10,"No synthetic ORB features");f.mbSemanticAnnotated=true;
    f.mvSemanticRegion.assign(f.N,SemanticRegion::BACKGROUND);
    Map map(0);Eigen::Vector3f world;f.UnprojectStereo(0,world);
    MapPoint point(world,&map,&f,0);point.nObs=3;
    f.mvpMapPoints[0]=&point;f.mvbOutlier.assign(f.N,false);
    f.mnId=1;f.mTimeStamp=1./30;
    Frame next(f);next.mnId=2;next.mTimeStamp=2./30;
    next.mvpMapPoints.assign(f.N,nullptr);next.mvDepth[0]=-1;next.mvuRight[0]=-1;
    const auto originalDepth=next.mvDepth,originalRight=next.mvuRight;
    auto config=c.stage2;config.backgroundRetry=true;Stage2SupportStats retry;
    const auto mask=cv::Mat::zeros(240,320,CV_8U);
    Stage1Features(next,"pre_background_retry",0,0);
    Require(RetryStage2Background(next,f,mask,config,retry)==1 && next.mvpMapPoints[0]==&point,"Background reuse failed");
    Stage1Features(next,"post_background_retry",0,0);
    Stage2CoarseSnapshot(next,true,0,0);Stage2CoarseSnapshot(next,false,0,0);
    Stage1Features(next,"pre_policy",0,0);Stage1Features(next,"optimizer_input",0,0);
    Stage1Features(next,"optimizer_result",0,0);
    Stage1Frame(next,2,next.mTimeStamp,0,0,2,2,false,true,false,KeyFrameDecisionContext(),true);
    Require(next.mvDepth==originalDepth && next.mvuRight==originalRight,"Depth/map creation inputs mutated");
    Require(RetryStage2Background(next,f,mask,config,retry)==0,"Duplicate MP reintroduced");
    next.mvpMapPoints.assign(f.N,nullptr);next.mvSemanticRegion.assign(f.N,SemanticRegion::PERSON_INTERIOR);
    next.mvCurrentB4State.assign(f.N,TemporalState::PENDING);
    Require(RetryStage2Background(next,f,mask,config,retry)==0,"P destination was matched");
    auto b4=B4Config();Require(b4.staticEnterCount==6&&!b4.pendingAllowMapCreation&&!b4.dynamicAllowMapCreation,"B4 baseline changed");
    std::cout<<"PASS Stage2 defaults, map/sensor split, measured-depth vetoes, retry identities, 44/60 reference, duplicates, weak pair and gap guards\n";
    return 0;
}
int main() {try{return Run();}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
