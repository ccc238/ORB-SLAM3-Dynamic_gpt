// Replays actual recorded B3/identity inputs through the existing B4 library.
// Optional suppression changes only evidence availability, never fabricates motion.
#include "B4TemporalStateMachine.h"
#include "Deep/InstanceAssociation.h"
#include <opencv2/core.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <unordered_map>

using namespace ORB_SLAM3;
int main(int argc,char** argv) {
 if(argc!=9){std::cerr<<"usage: replay config input output expiry suppress_track begin end identity_mode\n";return 2;}
 try {
  cv::FileStorage fs(argv[1],cv::FileStorage::READ);if(!fs.isOpened())throw std::runtime_error("config");
  B4Config cfg;cfg.enable=true;
  cfg.dynamicEnterCount=int(fs["B4.DynamicEnterCount"]);cfg.staticEnterCount=int(fs["B4.StaticEnterCount"]);
  cfg.dynamicRecoveryCount=int(fs["B4.DynamicRecoveryCount"]);cfg.trackTTL=int(fs["B4.TrackTTL"]);
  cfg.revokeStaticOnAmbiguous=!fs["B4.RevokeStaticOnAmbiguous"].empty()&&int(fs["B4.RevokeStaticOnAmbiguous"])!=0;
  cfg.evidenceExpiryEnable=std::stoi(argv[4])!=0;
  cfg.maxEvidenceGapSeconds=double(fs["B4.EvidenceExpiry.MaxGapSeconds"]);
  cfg.maxStaticAgeSeconds=double(fs["B4.EvidenceExpiry.MaxStaticAgeSeconds"]);
  const int suppress=std::stoi(argv[5]),begin=std::stoi(argv[6]),end=std::stoi(argv[7]);
  const bool identity=std::stoi(argv[8])!=0;
  B4TemporalStateMachine machine(cfg);
  std::ifstream in(argv[2]);std::ofstream out(argv[3]);if(!in||!out)throw std::runtime_error("input/output");
  out<<"frame,timestamp,instance,track,state,static_count,dynamic_count,recovery_count,evidence_age,counter_expired,static_expired,reason,missed_frames,suppressed\n"<<std::setprecision(17);
  long frame;double timestamp;int n,removed,reset;
  while(in>>frame>>timestamp>>n>>removed>>reset) {
   if(reset)machine.Reset();
   for(int k=0;k<removed;k++){int id;in>>id;machine.RemoveTrack(id);}
   std::vector<B3FusionResult> rows;std::unordered_map<int,InstanceAssociationResult> associations;
   for(int k=0;k<n;k++){
    B3FusionResult r;InstanceAssociationResult a;int category,reliable,geometry,inherit,pair,resetEvidence,x,y,w,h;
    in>>r.instance_id>>r.track_id>>category>>reliable>>geometry>>inherit>>pair>>resetEvidence>>x>>y>>w>>h;
    if(!in)throw std::runtime_error("truncated input");
    r.frame_id=frame;r.timestamp=timestamp;r.fusion_category=static_cast<B3FusionCategory>(category);
    r.geometry_state=static_cast<GeometryState>(geometry);
    r.fusion_reliable=reliable;r.bounding_box=cv::Rect(x,y,w,h);r.semantic_class_id=0;r.semantic_dynamic_prior=true;
    a.instanceId=r.instance_id;a.trackId=r.track_id;a.allowStateInheritance=inherit;a.allowGeometryPair=pair;
    if(identity&&resetEvidence)machine.ResetTrackEvidence(r.track_id);
    if(r.track_id==suppress&&frame>=begin&&frame<=end){r.fusion_reliable=false;r.geometry_state=GEOMETRY_STATE_UNRELIABLE;}
    rows.push_back(r);associations.emplace(r.track_id,a);
   }
   auto results=machine.Process(frame,timestamp,rows,800.f,identity?&associations:nullptr);
   for(const auto& r:results)out<<frame<<','<<timestamp<<','<<r.instanceId<<','<<r.trackId<<','<<B4MotionStateName(r.state)<<','
     <<r.nStatic<<','<<r.nDynamic<<','<<r.nRecovery<<','<<r.evidenceAgeSeconds<<','<<r.counterExpired<<','<<r.staticStateExpired<<','
     <<r.reasonCode<<','<<r.missedFrames<<','<<(r.trackId==suppress&&frame>=begin&&frame<=end)<<'\n';
  }
  if(!in.eof())throw std::runtime_error("invalid input");
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
 return 0;
}
