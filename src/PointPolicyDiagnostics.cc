#include "PointPolicyDiagnostics.h"
#include "FeaturePolicyEvaluator.h"
#include "DepthNeighborhood.h"
#include "MapPoint.h"
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <cstdint>
#include <limits>
#include <sys/stat.h>

namespace ORB_SLAM3 {
namespace {
struct Capture {
    bool enabled=false;
    cv::Mat depth;
    unsigned long frameId=0, snapshot=0;
    double timestamp=0;
    std::ofstream points, frames, acquisitions;
    Capture() {
        const char* directory=std::getenv("ORB_POINT_POLICY_DIAGNOSTIC_DIR");
        if(!directory || !*directory) return;
        struct stat info;
        if(stat(directory,&info)!=0 || !S_ISDIR(info.st_mode))
            throw std::runtime_error("Point diagnostic directory must already exist");
        const std::string base=std::string(directory)+"/";
        // Refuse existing outputs, including partial previous captures.
        for(const auto* name:{"points.csv","snapshots.csv","acquisitions.csv"}) {
            std::ifstream old(base+name);
            if(old.good()) throw std::runtime_error("Point diagnostic output already exists");
        }
        points.open(base+"points.csv");frames.open(base+"snapshots.csv");acquisitions.open(base+"acquisitions.csv");
        if(!points || !frames || !acquisitions) throw std::runtime_error("Cannot open point diagnostic outputs");
        points<<"snapshot_id,sequence_id,map_id,frame_id,timestamp,phase,branch,feature_index,u,v,u_undist,v_undist,octave,region,instance_id,track_id,previous_state,current_state,proposed_policy,has_map_point,map_point_id,map_observations,map_bad,outlier,depth_m,depth_quality_valid,depth_quality_reason,depth_median_m,depth_spread_m,depth_valid_samples,depth_eligible_samples,world_x,world_y,world_z,predicted_x,predicted_y,predicted_z,reprojection_px,map_residual_x_m,map_residual_y_m,map_residual_z_m,map_residual_m\n";
        frames<<"snapshot_id,sequence_id,map_id,frame_id,timestamp,phase,branch,N,has_pose,pose_reliable,pose_reason,fx,fy,cx,cy,t00,t01,t02,t03,t10,t11,t12,t13,t20,t21,t22,t23,input_hash_before,input_hash_after\n";
        acquisitions<<"frame_id,timestamp,rows,cols\n";
        points<<std::setprecision(17);frames<<std::setprecision(17);acquisitions<<std::setprecision(17);
        enabled=true;
    }
};
Capture& State() { static Capture capture;return capture; }
// Frame-owned inputs only. MapPoint contents may legitimately change on mapping
// threads, so they are read under their own accessors and excluded from this hash.
uint64_t FrameHash(const Frame& f) {
    uint64_t h=14695981039346656037ULL;
    auto bytes=[&](const void* pointer,size_t size) {
        const auto* p=static_cast<const unsigned char*>(pointer);
        for(size_t i=0;i<size;++i) {h^=p[i];h*=1099511628211ULL;}
    };
    bytes(&f.N,sizeof(f.N));bytes(&f.mnId,sizeof(f.mnId));bytes(&f.mTimeStamp,sizeof(f.mTimeStamp));
    for(const auto& keys:{&f.mvKeys,&f.mvKeysUn}) for(const auto& k:*keys) {
        bytes(&k.pt.x,sizeof(float));bytes(&k.pt.y,sizeof(float));bytes(&k.octave,sizeof(int));
        bytes(&k.angle,sizeof(float));bytes(&k.response,sizeof(float));bytes(&k.size,sizeof(float));
    }
    for(int r=0;r<f.mDescriptors.rows;++r) bytes(f.mDescriptors.ptr(r),f.mDescriptors.cols*f.mDescriptors.elemSize());
    for(float z:f.mvDepth) bytes(&z,sizeof(z));
    for(auto* p:f.mvpMapPoints) {const auto address=reinterpret_cast<uintptr_t>(p);bytes(&address,sizeof(address));}
    for(bool b:f.mvbOutlier) bytes(&b,sizeof(b));
    for(bool b:f.mvDynamicExcluded) bytes(&b,sizeof(b));
    for(auto v:f.mvFeaturePolicy) bytes(&v,sizeof(v));
    for(auto v:f.mvSemanticRegion) bytes(&v,sizeof(v));
    for(auto v:f.mvPreviousB4State) bytes(&v,sizeof(v));
    for(auto v:f.mvCurrentB4State) bytes(&v,sizeof(v));
    for(auto v:f.mvTrackId) bytes(&v,sizeof(v));
    for(auto v:f.mvInstanceId) bytes(&v,sizeof(v));
    const bool has=f.HasPose();bytes(&has,sizeof(has));
    if(has) {const auto pose=f.GetPose().matrix();bytes(pose.data(),16*sizeof(float));}
    return h;
}
const char* Region(SemanticRegion r) {
    switch(r) {case SemanticRegion::BACKGROUND:return "BACKGROUND";
    case SemanticRegion::PERSON_INTERIOR:return "INTERIOR";
    case SemanticRegion::PERSON_BOUNDARY:return "BOUNDARY";default:return "UNKNOWN";}
}
const char* Temporal(TemporalState s) {
    switch(s) {case TemporalState::STATIC:return "S";case TemporalState::PENDING:return "P";
    case TemporalState::DYNAMIC:return "D";default:return "UNKNOWN";}
}
std::string Csv(const std::string& s) {
    std::string result="\"";for(char c:s) {if(c=='\"')result+='\"';result+=c;}return result+'\"';
}
}

void PointPolicyDiagnosticDepth(unsigned long frameId,double timestamp,const cv::Mat& depth) {
    auto& capture=State();if(!capture.enabled)return;
    if(depth.type()!=CV_32FC1)throw std::runtime_error("Point diagnostic expects metric float depth");
    capture.frameId=frameId;capture.timestamp=timestamp;capture.depth=depth.clone();
    capture.acquisitions<<frameId<<','<<timestamp<<','<<depth.rows<<','<<depth.cols<<'\n';
    capture.acquisitions.flush();
    if(!capture.acquisitions)throw std::runtime_error("Point acquisition write failed");
}

void CapturePointPolicy(const Frame& f,const char* phase,const char* branch,unsigned long sequenceId,
    long mapId,bool reliable,const std::string& reason,const B2Config& config,
    const std::vector<YOLOSegInstance>& instances) {
    auto& c=State();if(!c.enabled)return;
    if(c.frameId!=f.mnId || c.timestamp!=f.mTimeStamp || !f.SemanticMetadataAligned() ||
       f.mvKeys.size()!=size_t(f.N) || f.mvKeysUn.size()!=size_t(f.N) ||
       f.mvDepth.size()!=size_t(f.N) || f.mvpMapPoints.size()!=size_t(f.N) || f.mvbOutlier.size()!=size_t(f.N))
        throw std::runtime_error("Point diagnostic frame/index mismatch");
    const auto before=FrameHash(f);
    const auto policies=ComputeFeaturePolicies(f,std::string(phase)=="pre_coarse"?
        FeaturePolicyPhase::COARSE:FeaturePolicyPhase::FINE,true);
    const auto pose=f.GetPose();const bool hasPose=f.HasPose() && pose.matrix().allFinite();
    const auto snapshot=c.snapshot++;
    const double nan=std::numeric_limits<double>::quiet_NaN();
    auto number=[&](double x) {if(std::isfinite(x))c.points<<x;};
    for(int i=0;i<f.N;++i) {
        const auto& k=f.mvKeys[i];const auto& u=f.mvKeysUn[i];const auto* point=f.mvpMapPoints[i];
        cv::Mat mask;
        if(f.mvInstanceId[i]>=0) for(const auto& instance:instances)
            if(instance.association.instanceId==f.mvInstanceId[i]) {mask=instance.mask;break;}
        const auto quality=InspectDepthNeighborhood(c.depth,k.pt,mask,config.reliability,
            config.minDepthMeters,config.maxDepthMeters);
        Eigen::Vector3f world,predicted;world.setConstant(nan);predicted.setConstant(nan);
        double reprojection=nan,rx=nan,ry=nan,rz=nan,residual=nan;
        int observations=0;bool bad=false;
        if(point) {
            // Existing accessors are non-const but only lock and read point state.
            auto* readable=const_cast<MapPoint*>(point);
            world=readable->GetWorldPos();observations=readable->Observations();bad=readable->isBad();
            if(hasPose && world.allFinite()) {
                predicted=pose*world;
                if(predicted.z()>0 && predicted.allFinite()) {
                    reprojection=std::hypot(f.fx*predicted.x()/predicted.z()+f.cx-u.pt.x,
                        f.fy*predicted.y()/predicted.z()+f.cy-u.pt.y);
                    if(std::isfinite(f.mvDepth[i]) && f.mvDepth[i]>0) {
                        const double z=f.mvDepth[i];
                        rx=(u.pt.x-f.cx)*z/f.fx-predicted.x();
                        ry=(u.pt.y-f.cy)*z/f.fy-predicted.y();rz=z-predicted.z();
                        residual=std::sqrt(rx*rx+ry*ry+rz*rz);
                    }
                }
            }
        }
        c.points<<snapshot<<','<<sequenceId<<','<<mapId<<','<<f.mnId<<','<<f.mTimeStamp<<','<<phase<<','<<branch<<','<<i
            <<','<<k.pt.x<<','<<k.pt.y<<','<<u.pt.x<<','<<u.pt.y<<','<<k.octave<<','<<Region(f.mvSemanticRegion[i])
            <<','<<f.mvInstanceId[i]<<','<<f.mvTrackId[i]<<','<<Temporal(f.mvPreviousB4State[i])
            <<','<<Temporal(f.mvCurrentB4State[i])<<','<<int(policies[i])<<','<<bool(point)<<',';
        if(point)c.points<<point->mnId;
        c.points<<','<<observations<<','<<bad<<','<<f.mvbOutlier[i]<<',';number(f.mvDepth[i]);
        c.points<<','<<quality.valid<<','<<quality.reason<<','<<quality.depth<<','<<quality.spread
            <<','<<quality.validSamples<<','<<quality.eligibleSamples;
        for(double value:{double(world.x()),double(world.y()),double(world.z()),double(predicted.x()),
            double(predicted.y()),double(predicted.z()),reprojection,rx,ry,rz,residual}) {c.points<<',';number(value);}
        c.points<<'\n';
    }
    const auto after=FrameHash(f);
    c.frames<<snapshot<<','<<sequenceId<<','<<mapId<<','<<f.mnId<<','<<f.mTimeStamp<<','<<phase<<','<<branch
        <<','<<f.N<<','<<hasPose<<','<<reliable<<','<<Csv(reason)<<','<<f.fx<<','<<f.fy<<','<<f.cx<<','<<f.cy;
    const auto matrix=pose.matrix();
    for(int r=0;r<3;++r)for(int col=0;col<4;++col) {c.frames<<',';if(hasPose)c.frames<<matrix(r,col);}
    c.frames<<','<<before<<','<<after<<'\n';c.points.flush();c.frames.flush();
    if(before!=after)throw std::runtime_error("Point diagnostic modified Frame inputs");
    if(!c.frames || !c.points)throw std::runtime_error("Point diagnostic CSV write failed");
}
}
