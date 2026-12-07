#include "Stage2BackgroundSupport.h"
#include "DepthNeighborhood.h"
#include "MapPoint.h"
#include "ORBmatcher.h"
#include "GeometricCamera.h"
#include <chrono>
#include <set>
#include <algorithm>

namespace ORB_SLAM3 {
bool Stage2MapSupport(bool sensorValid,int observations,bool bad,const Stage2Config& c) {
    return !bad && (sensorValid ? observations>=1 : c.mapPointSupport && observations>=c.minMapObservations);
}
const char* Stage2PairReason(bool current,bool previous,bool consecutive,double dt,const Stage2Config& c) {
    if(!current && !previous) return "BOTH_WEAK";
    if(!current) return "CURRENT_WEAK";
    if(!previous) return "PREVIOUS_WEAK_RECOVERY_TAIL";
    if(!consecutive) return "NONCONSECUTIVE";
    if(!std::isfinite(dt)||dt<=0) return "INVALID_DT";
    if(dt>c.maxPairGapSeconds) return "GAP_EXCEEDED";
    return "RELIABLE_PAIR";
}
float RecoverStage2BackgroundDepth(const cv::Mat& depth,const cv::Mat& excluded,
    const cv::Point2f& pixel,float predictedDepth,float reprojection,float minDepth,float maxDepth,
    const B2ReliabilityConfig& quality,const Stage2Config& c,Stage2SupportStats& s) {
    ++s.depthAttempted;
    if(depth.type()!=CV_32FC1 || depth.empty() || excluded.size()!=depth.size() || excluded.type()!=CV_8UC1 ||
       !std::isfinite(pixel.x)||!std::isfinite(pixel.y)) {++s.depthMissing;return -1;}
    const int x=cvRound(pixel.x),y=cvRound(pixel.y);
    if(x<1||y<1||x>=depth.cols-1||y>=depth.rows-1) {++s.depthSparse;return -1;}
    for(int v=y-1;v<=y+1;++v) for(int u=x-1;u<=x+1;++u)
        if(excluded.at<uchar>(v,u)) {++s.depthMask;return -1;}
    auto strict=quality; strict.depthRadius=1;
    strict.minDepthSamples=std::max(8,std::min(9,quality.minDepthSamples));
    strict.minDepthValidRatio=std::max(8.f/9,quality.minDepthValidRatio);
    const auto sample=InspectDepthNeighborhood(depth,pixel,cv::Mat(),strict,minDepth,maxDepth);
    if(!sample.valid) {
        if(sample.edge) ++s.depthEdge;
        else if(sample.validSamples==0) ++s.depthMissing;
        else ++s.depthSparse;
        return -1;
    }
    // Map depth is a consistency veto, never the returned measurement.
    if(!std::isfinite(predictedDepth)||predictedDepth<=0||!std::isfinite(reprojection)||
       reprojection<0 || reprojection>quality.maxBackgroundReprojection ||
       std::abs(sample.depth-predictedDepth)>c.recoveryAbsolute+c.recoveryRelative*sample.depth) {
        ++s.depthInconsistent;return -1;
    }
    ++s.depthRecovered; return sample.depth;
}
int RetryStage2Background(Frame& current,const Frame& previous,const cv::Mat& excluded,
    const Stage2Config& c,Stage2SupportStats& s) {
    if(!c.backgroundRetry || !current.HasPose() || !current.GetPose().matrix().allFinite() ||
       !previous.mbSemanticAnnotated || !previous.SemanticMetadataAligned() ||
       !current.mbSemanticAnnotated || !current.SemanticMetadataAligned() ||
       current.Nleft!=-1 || previous.Nleft!=-1 || !current.mpCamera ||
       current.mvpMapPoints.size()!=size_t(current.N) || current.mvKeysUn.size()!=size_t(current.N) ||
       previous.mvpMapPoints.size()!=size_t(previous.N) || previous.mvbOutlier.size()!=size_t(previous.N) ||
       excluded.empty() || excluded.type()!=CV_8UC1) return 0;
    const auto start=std::chrono::steady_clock::now();
    std::set<unsigned long> used;
    for(auto* p:current.mvpMapPoints) if(p) used.insert(p->mnId);
    struct Proposal {int index,dist,second; MapPoint* point;};
    std::vector<Proposal> proposals;
    std::vector<int> reverseBest(current.N,257),reverseSecond(current.N,257);
    std::vector<MapPoint*> reversePoint(current.N,nullptr);
    std::set<unsigned long> seedIds;
    for(int i=0;i<previous.N;++i) {
        auto* p=previous.mvpMapPoints[i];
        if(!p||previous.mvbOutlier[i]||previous.mvSemanticRegion[i]!=SemanticRegion::BACKGROUND||
           p->isBad()||p->Observations()<c.minMapObservations||used.count(p->mnId)||
           !seedIds.insert(p->mnId).second) continue;
        ++s.seeds;
        const Eigen::Vector3f pc=current.GetPose()*p->GetWorldPos();
        if(!pc.allFinite()||pc.z()<=0) continue;
        const Eigen::Vector2f uv=current.mpCamera->project(pc);
        if(!uv.allFinite()||uv.x()<0||uv.y()<0||uv.x()>=excluded.cols||uv.y()>=excluded.rows) continue;
        ++s.projected;
        const auto descriptor=p->GetDescriptor();
        if(descriptor.empty()||descriptor.type()!=CV_8U||descriptor.cols!=32) continue;
        const int octave=previous.mvKeysUn[i].octave;
        if(octave<0||octave>=int(current.mvScaleFactors.size())) continue;
        const float radius=c.retryRadius*current.mvScaleFactors[octave];
        int best=257,second=257,index=-1;
        for(auto j:current.GetFeaturesInArea(uv.x(),uv.y(),radius,std::max(0,octave-1),octave+1)) {
            if(current.mvpMapPoints[j]||current.mvSemanticRegion[j]!=SemanticRegion::BACKGROUND) continue;
            const auto raw=current.mvKeys[j].pt;
            if(!std::isfinite(raw.x)||!std::isfinite(raw.y)) continue;
            const int x=cvRound(raw.x),y=cvRound(raw.y);
            if(x<0||y<0||x>=excluded.cols||y>=excluded.rows||excluded.at<uchar>(y,x)) continue;
            if(j<current.mvuRight.size() && current.mvuRight[j]>=0 &&
               std::abs(uv.x()-current.mbf/pc.z()-current.mvuRight[j])>2.5f) continue;
            ++s.comparisons;
            const int d=ORBmatcher::DescriptorDistance(descriptor,current.mDescriptors.row(j));
            if(d<best) {second=best;best=d;index=j;} else if(d<second) second=d;
            if(d<reverseBest[j]) {reverseSecond[j]=reverseBest[j];reverseBest[j]=d;reversePoint[j]=p;}
            else if(d<reverseSecond[j]) reverseSecond[j]=d;
        }
        if(index>=0 && best<=c.maxHamming && best<c.descriptorRatio*second)
            proposals.push_back({index,best,second,p});
    }
    const int before=s.retryAccepted;
    for(const auto& p:proposals) if(!current.mvpMapPoints[p.index] && reversePoint[p.index]==p.point &&
        p.dist<c.descriptorRatio*reverseSecond[p.index] && used.insert(p.point->mnId).second) {
        current.mvpMapPoints[p.index]=p.point;
        current.mvbOutlier[p.index]=false;
        ++s.retryAccepted;
    }
    s.retryMs+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    return s.retryAccepted-before;
}
}
