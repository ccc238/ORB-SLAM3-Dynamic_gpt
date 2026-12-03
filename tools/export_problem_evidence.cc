// Non-invasive evidence exporter. Links the existing SLAM shared library.
#include "System.h"
#include "MapPoint.h"
#include "ORBextractor.h"
#include "Deep/DynamicDetector.h"
#include "Deep/InstanceTrackManager.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <unordered_map>
#include <cmath>

int main(int argc,char** argv) {
 if(argc!=9){std::cerr<<"usage: exporter features|tracking detector_yaml slam_yaml dataset associations output limit vocabulary\n";return 2;}
 try {
  const bool tracking=std::string(argv[1])=="tracking";
  const std::string output=std::string(argv[6])+"/",root=std::string(argv[4])+"/";
  cv::FileStorage fs(argv[2],cv::FileStorage::READ);
  if(!fs.isOpened())throw std::runtime_error("Cannot read config");
  const bool rgb=int(fs["Camera.RGB"])!=0;const double depthFactor=double(fs["RGBD.DepthMapFactor"]);
  if(rgb||depthFactor<=0)throw std::runtime_error("Exporter expects explicit BGR imread config and positive depth factor");
  for(const char* k:{"Camera1.k1","Camera1.k2","Camera1.p1","Camera1.p2"})
   if(std::abs(double(fs[k]))>1e-9)throw std::runtime_error("Nonzero distortion requires pixel-coordinate adaptation");
  ORB_SLAM3::DynamicDetector detector(argv[2]);
  ORB_SLAM3::InstanceTrackManager manager(detector.B4(),detector.Association());
  ORB_SLAM3::ORBextractor extractor{int(fs["ORBextractor.nFeatures"]),double(fs["ORBextractor.scaleFactor"]),
   int(fs["ORBextractor.nLevels"]),int(fs["ORBextractor.iniThFAST"]),int(fs["ORBextractor.minThFAST"])};
  std::unique_ptr<ORB_SLAM3::System> slam;
  if(tracking)slam.reset(new ORB_SLAM3::System(argv[8],argv[3],ORB_SLAM3::System::RGBD,false));
  std::ifstream input(argv[5]);std::ofstream frames(output+"frames.csv"),inst(output+"instances.csv"),features(output+"features.csv"),points(output+"associations.csv");
  frames<<"frame,timestamp,rgb,depth,baseline_orb,baseline_in_mask,postmask_kept,reextract_orb,reextract_in_mask,rejected_fast,tracking_state\n";
  inst<<"frame,timestamp,instance,track_id,x,y,w,h,confidence,status,mask\n";
  features<<"frame,method,index,u,v,in_mask\n";
  points<<"frame,timestamp,feature_index,u,v,map_point_id,observations,world_x,world_y,world_z,in_safe_mask,instance,track_id,depth_m\n";
  for(auto* stream:{&frames,&inst,&features,&points})*stream<<std::setprecision(17);
  struct Snapshot {Eigen::Vector3f position;int observations;int frame;};
  std::unordered_map<unsigned long,Snapshot> seen;
  int f=0;const int limit=std::stoi(argv[7]);std::string line;
  while(std::getline(input,line)&&f<limit){
   if(line.empty()||line[0]=='#')continue;
   std::istringstream row(line);double stamp,dt;std::string rp,dp;
   if(!(row>>stamp>>rp>>dt>>dp))throw std::runtime_error("Bad association row");
   cv::Mat image=cv::imread(root+rp,cv::IMREAD_UNCHANGED),depth=cv::imread(root+dp,cv::IMREAD_UNCHANGED),gray,meters;
   if(image.empty()||depth.empty()||image.channels()!=3)throw std::runtime_error("Invalid RGB-D input");
   cv::cvtColor(image,gray,cv::COLOR_BGR2GRAY);depth.convertTo(meters,CV_32F,1./depthFactor);
   cv::Mat unionMask=detector.Detect(image,false,stamp);
   auto& instances=detector.MutableLastRGBDInstances();manager.Associate(instances,image.size(),f,stamp,gray,meters);
   std::ostringstream prefix;prefix<<std::setw(4)<<std::setfill('0')<<f;
   cv::imwrite(output+"masks/"+prefix.str()+"_union.png",unionMask);
   std::vector<cv::Mat> safe;
   for(size_t j=0;j<instances.size();++j){
    const auto& p=instances[j];std::string mask="masks/"+prefix.str()+"_instance_"+std::to_string(j)+".png";
    cv::imwrite(output+mask,p.mask);cv::Mat inner;
    cv::erode(p.mask,inner,cv::getStructuringElement(cv::MORPH_ELLIPSE,cv::Size(11,11)));safe.push_back(inner);
    inst<<f<<','<<stamp<<','<<j<<','<<p.trackId<<','<<p.boundingBox.x<<','<<p.boundingBox.y<<','<<p.boundingBox.width<<','<<p.boundingBox.height<<','<<p.confidence<<','<<ORB_SLAM3::AssociationStatusName(p.association.associationStatus)<<','<<mask<<'\n';
   }
   int nbase=0,ninside=0,nre=0,nreinside=0,rejected=0,state=-1;
   if(!tracking){
    std::vector<cv::KeyPoint> base,masked;cv::Mat descriptors;std::vector<int> overlap{0,0};
    extractor(gray,cv::Mat(),base,descriptors,overlap);nbase=base.size();
    for(size_t i=0;i<base.size();++i){const auto& k=base[i];int x=cvRound(k.pt.x),y=cvRound(k.pt.y);
     bool inside=x>=0&&y>=0&&x<unionMask.cols&&y<unionMask.rows&&unionMask.at<uchar>(y,x);ninside+=inside;
     features<<f<<",baseline,"<<i<<','<<k.pt.x<<','<<k.pt.y<<','<<inside<<'\n';
    }
    extractor(gray,unionMask,masked,descriptors,overlap);nre=masked.size();rejected=extractor.LastMaskedRejected();
    for(size_t i=0;i<masked.size();++i){const auto& k=masked[i];int x=cvRound(k.pt.x),y=cvRound(k.pt.y);
     bool inside=x>=0&&y>=0&&x<unionMask.cols&&y<unionMask.rows&&unionMask.at<uchar>(y,x);nreinside+=inside;
     features<<f<<",masked_reextract,"<<i<<','<<k.pt.x<<','<<k.pt.y<<','<<inside<<'\n';
    }
   }else{
    slam->TrackRGBD(image,depth,stamp);state=slam->GetTrackingState();
    auto keys=slam->GetTrackedKeyPointsUn();auto map=slam->GetTrackedMapPoints();
    if(keys.size()!=map.size())throw std::runtime_error("Public tracked-keypoint/map arrays not aligned");
    for(size_t i=0;i<keys.size();++i){auto* p=map[i];if(!p||p->isBad()||p->Observations()<=0)continue;
     const auto k=keys[i];const int x=cvRound(k.pt.x),y=cvRound(k.pt.y);if(x<0||y<0||x>=meters.cols||y>=meters.rows)continue;
     const float z=meters.at<float>(y,x);int j=-1;
     if(std::isfinite(z)&&z>=.3&&z<=5)for(size_t s=0;s<safe.size();++s)if(safe[s].at<uchar>(y,x)){j=s;break;}
     const Eigen::Vector3f position=p->GetWorldPos();if(!position.allFinite())continue;
     points<<f<<','<<stamp<<','<<i<<','<<k.pt.x<<','<<k.pt.y<<','<<p->mnId<<','<<p->Observations()<<','<<position.x()<<','<<position.y()<<','<<position.z()<<','<<(j>=0)<<','<<j<<','<<(j>=0?instances[j].trackId:-1)<<','<<z<<'\n';
     seen[p->mnId]={position,p->Observations(),f};
    }
   }
   frames<<f<<','<<stamp<<','<<rp<<','<<dp<<','<<nbase<<','<<ninside<<','<<nbase-ninside<<','<<nre<<','<<nreinside<<','<<rejected<<','<<state<<'\n';
   frames.flush();inst.flush();features.flush();points.flush();
   if(f%20==0)std::cout<<"EXPORT frame="<<f<<" mode="<<(tracking?"tracking":"features")<<std::endl;
   ++f;
  }
  if(slam){
   slam->Shutdown();slam->SaveTrajectoryTUM(output+"CameraTrajectory.txt");slam->SaveKeyFrameTrajectoryTUM(output+"KeyFrameTrajectory.txt");
   std::ofstream cloud(output+"observed_map_subset.csv");cloud<<"map_point_id,x,y,z,observations,last_sample_frame\n";cloud<<std::setprecision(17);
   for(const auto& entry:seen){const auto& s=entry.second;auto v=s.position;cloud<<entry.first<<','<<v.x()<<','<<v.y()<<','<<v.z()<<','<<s.observations<<','<<s.frame<<'\n';}
  }
  std::cout<<"EXPORT completed frames="<<f<<std::endl;
  if(!f||!frames||!features||!points||!inst)throw std::runtime_error("Empty input or output error");
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
