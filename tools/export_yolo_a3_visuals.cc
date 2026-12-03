// Read-only component replay using the same detector and A3 manager as Tracking.
#include "Deep/DynamicDetector.h"
#include "Deep/InstanceTrackManager.h"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

int main(int argc,char** argv) {
    if(argc!=6) {std::cerr<<"Usage: export settings dataset associations output max_frames\n";return 2;}
    try {
        cv::FileStorage fs(argv[1],cv::FileStorage::READ);
        if(!fs.isOpened())throw std::runtime_error("Cannot open settings");
        const bool rgb=int(fs["Camera.RGB"])!=0;
        const double factor=double(fs["RGBD.DepthMapFactor"]);
        if(factor<=0)throw std::runtime_error("Invalid depth factor");
        ORB_SLAM3::DynamicDetector detector(argv[1]);
        if(detector.Association().mode!=3)throw std::runtime_error("Requires actual A3 config");
        ORB_SLAM3::InstanceTrackManager tracks(detector.B4(),detector.Association());
        const std::string root=std::string(argv[2])+"/",out=std::string(argv[4])+"/";
        std::ifstream input(argv[3]);
        std::ofstream records(out+"instances.csv"),frames(out+"frames.csv");
        if(!input||!records||!frames)throw std::runtime_error("Cannot open input/output");
        records<<"frame_id,timestamp,instance_id,track_id,class_id,confidence,x,y,w,h,status,cost,row_margin,column_margin,inherit,geometry_pair,flow_support,depth_available,prediction,reason,mask\n";
        frames<<"frame_id,timestamp,rgb,depth,instances,inference_ms,association_ms\n";
        records<<std::setprecision(17);frames<<std::setprecision(17);
        int frame=0; const int limit=std::stoi(argv[5]);std::string line;
        while(std::getline(input,line) && frame<limit) {
            if(line.empty()||line[0]=='#')continue;
            std::istringstream row(line);double stamp,depthstamp;std::string rp,dp;
            if(!(row>>stamp>>rp>>depthstamp>>dp))throw std::runtime_error("Invalid association row");
            cv::Mat image=cv::imread(root+rp,cv::IMREAD_UNCHANGED);
            cv::Mat depth=cv::imread(root+dp,cv::IMREAD_UNCHANGED),gray,meters;
            if(image.empty()||depth.empty())throw std::runtime_error("Missing image");
            if(image.channels()!=3)throw std::runtime_error("Expected three-channel RGB-D image");
            cv::cvtColor(image,gray,rgb?cv::COLOR_RGB2GRAY:cv::COLOR_BGR2GRAY);
            depth.convertTo(meters,CV_32F,1.0/factor);
            detector.Detect(image,rgb,stamp);
            auto& instances=detector.MutableLastRGBDInstances();
            tracks.Associate(instances,image.size(),frame,stamp,gray,meters);
            frames<<frame<<','<<stamp<<','<<rp<<','<<dp<<','<<instances.size()<<','<<detector.LastInferenceMs()<<','<<tracks.ProcessingMs()<<'\n';
            for(size_t i=0;i<instances.size();++i) {
                const auto& p=instances[i]; const auto& a=p.association;
                std::ostringstream name;name<<"masks/"<<std::setw(4)<<std::setfill('0')<<frame<<"_"<<i<<".png";
                if(!cv::imwrite(out+name.str(),p.mask))throw std::runtime_error("Cannot save mask");
                records<<frame<<','<<stamp<<','<<i<<','<<p.trackId<<','<<p.classId<<','<<p.confidence<<','
                    <<p.boundingBox.x<<','<<p.boundingBox.y<<','<<p.boundingBox.width<<','<<p.boundingBox.height<<','
                    <<ORB_SLAM3::AssociationStatusName(a.associationStatus)<<','<<a.associationCost<<','<<a.rowMargin<<','<<a.columnMargin<<','
                    <<a.allowStateInheritance<<','<<a.allowGeometryPair<<','<<a.flowSupport<<','<<a.depthAvailable<<','<<a.prediction<<','<<a.reason<<','<<name.str()<<'\n';
            }
            if(frame%20==0)std::cout<<"frame="<<frame<<" instances="<<instances.size()<<std::endl;
            ++frame;
        }
        if(!frame||!records||!frames)throw std::runtime_error("No frames or output failure");
        std::cout<<"Completed "<<frame<<" contiguous frames; association mode A3."<<std::endl;
    }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
