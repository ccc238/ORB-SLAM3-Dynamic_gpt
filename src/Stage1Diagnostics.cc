#include "Stage1Diagnostics.h"
#include "FeaturePolicyEvaluator.h"
#include "MapPoint.h"
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <sys/stat.h>

namespace ORB_SLAM3 {
const char* Stage1PendingClass(const B2PersonInstance* p) {
    // Match the report's current-geometry partition, independent of how B4
    // freezes AMBIGUOUS evidence. Never derive truth from the temporal state.
    if (!p) return "MEASUREMENT_UNRELIABLE";
    if (p->geometryFailureReason == AMBIGUOUS_GEOMETRIC_EVIDENCE)
        return "GEOMETRY_AMBIGUOUS";
    if (p->evidenceSufficient && p->geometryDecision == GEOM_STATIC_CANDIDATE)
        return "RELIABLE_STATIC_WAIT";
    if (p->evidenceSufficient && p->geometryDecision == GEOM_MOVING_CANDIDATE)
        return "RELIABLE_MOVING_OTHER";
    return "MEASUREMENT_UNRELIABLE";
}
namespace {
struct State {
    bool enabled=false;
    std::ofstream instances, features, frames, stage2Frames, stage2Pairs;
    std::string directory;
    unsigned long sequence=0;
    long map=-1, frame=-1;
    float minDepth=0, maxDepth=0;
    cv::Mat rawMask, expandedMask, maskBand;
    int maskRadius=0, coarseAttempt=0;
    long coarseFrame=-1, coarseMap=-1;
    unsigned long coarseSequence=0;
    double coarseTimestamp=-1;
    std::map<int,std::string> categories;
    State() {
        const char* directory=std::getenv("ORB_STAGE1_DIAGNOSTIC_DIR");
        if (!directory || !*directory) return;
        struct stat info;
        if (stat(directory,&info) || !S_ISDIR(info.st_mode))
            throw std::runtime_error("Stage1 directory must already exist");
        const std::string base=std::string(directory)+"/";
        this->directory=base;
        for (const auto* name:{"stage1_instances.csv","stage1_features.csv","stage1_frames.csv"})
            if (std::ifstream(base+name).good())
                throw std::runtime_error("Stage1 refuses existing sidecar output");
        instances.open(base+"stage1_instances.csv");
        features.open(base+"stage1_features.csv");
        frames.open(base+"stage1_frames.csv");
        if (!instances || !features || !frames) throw std::runtime_error("Cannot open Stage1 outputs");
        instances << "sequence_id,map_id,frame_id,timestamp,instance_id,track_id,is_lost,previous_state,current_state,state_transition,p_class,b4_evidence,geometry_failure,static_count,static_required,background_pairs,background_required,low_background_support,valid_depth_matches,valid_geometry,depth_required,depth_invalid,depth_edges,low_depth_support,coarse_background_samples,coarse_background_required,low_coarse_background,coarse_pose_reliable,local_motion_label,moving_fraction,geometry_pair_allowed,state_inheritance_allowed,coarse_quality_available,depth_min_m,depth_max_m\n";
        features << "sequence_id,map_id,frame_id,timestamp,stage,feature_index,instance_id,track_id,region,current_state,p_class,map_point_id,map_observations,map_bad,outlier,depth_m,depth_in_range,semantic_boundary,local_motion_label,baseline_pose_allowed,map_allowed,shadow_candidate,optimizer_eligible,reprojection_px,raw_mask_inside,expanded_mask_excluded,mask_boundary_band,mask_band_radius\n";
        frames << "sequence_id,map_id,frame_id,timestamp,frame_identity_valid,incoming_state,tracking_state,tracking_transition,relocalized,optimizer_executed,fine_failed,keyframe_guard_active,keyframe_needed,keyframe_attempted,keyframe_created,required_static_support,final_inliers,pose_valid,tx,ty,tz,qx,qy,qz,qw,experiment_mode,ate_m,rpe_translation_m,rpe_rotation_rad,ground_truth_status\n";
        for (auto* stream:{&instances,&features,&frames}) *stream << std::setprecision(17);
        enabled=true;
    }
};
State& Capture() { static State state; return state; }
void Flush(std::ofstream& stream) {
    stream.flush();
    if (!stream) throw std::runtime_error("Stage1 sidecar write failed");
}
}
void Stage1Evidence(unsigned long sequence,long map,long frame,double timestamp,
    const std::vector<B4StateResult>& states,const B2Result* evidence,
    const CoarsePoseQuality& q,const B2Config& config,const B4Config& temporal) {
    auto& c=Capture(); if (!c.enabled) return;
    c.sequence=sequence; c.map=map; c.frame=frame; c.categories.clear();
    c.minDepth=config.minDepthMeters; c.maxDepth=config.maxDepthMeters;
    c.rawMask.release(); c.expandedMask.release(); c.maskBand.release();
    c.maskRadius=config.backgroundExclusionDilateRadius;
    if (evidence) for (const auto& p:evidence->persons) {
        if (p.mask.empty() || p.mask.type()!=CV_8UC1) continue;
        if (c.rawMask.empty()) c.rawMask=cv::Mat::zeros(p.mask.size(),CV_8UC1);
        if (p.mask.size()==c.rawMask.size()) cv::bitwise_or(c.rawMask,p.mask,c.rawMask);
    }
    if (!c.rawMask.empty()) {
        const int r=c.maskRadius;
        cv::Mat kernel=cv::Mat::zeros(2*r+1,2*r+1,CV_8UC1), eroded;
        for (int y=-r;y<=r;++y) for (int x=-r;x<=r;++x)
            if (x*x+y*y<=r*r) kernel.at<uchar>(y+r,x+r)=255;
        cv::dilate(c.rawMask,c.expandedMask,kernel);
        cv::erode(c.rawMask,eroded,kernel,cv::Point(-1,-1),1,cv::BORDER_CONSTANT,cv::Scalar(0));
        cv::compare(c.expandedMask,eroded,c.maskBand,cv::CMP_NE);
    }
    for (const auto& s:states) {
        const B2PersonInstance* p=nullptr;
        if (evidence) for (const auto& item:evidence->persons)
            if (item.instanceId==s.instanceId && item.trackId==s.trackId) {p=&item;break;}
        const std::string category=s.isLost ? "NO_CURRENT_OBSERVATION" :
            s.state==B4MotionState::PENDING ? Stage1PendingClass(p) : "NOT_PENDING";
        if (!s.isLost) c.categories[s.trackId]=category;
        c.instances << sequence << ',' << map << ',' << frame << ',' << timestamp << ','
            << s.instanceId << ',' << s.trackId << ',' << s.isLost << ','
            << B4MotionStateName(s.previousState) << ',' << B4MotionStateName(s.state) << ','
            << s.stateTransition << ',' << category << ',' << B4EvidenceTypeName(s.evidenceType) << ',';
        if (p) c.instances << int(p->geometryFailureReason);
        c.instances << ',' << s.nStatic << ',' << temporal.staticEnterCount << ',';
        if (p) c.instances << p->backgroundSampleCount;
        c.instances << ',' << config.minBackgroundSamples << ',';
        if (p) c.instances << (p->backgroundSampleCount<config.minBackgroundSamples);
        c.instances << ','; if (p) c.instances << p->depthValidMatchCount;
        c.instances << ','; if (p) c.instances << p->validGeometryCount;
        c.instances << ',' << config.minValidFeatures << ',';
        if (p) c.instances << p->depthInvalidCount;
        c.instances << ','; if (p) c.instances << p->depthEdgeCount;
        c.instances << ','; if (p) c.instances << (p->depthValidMatchCount<config.minValidFeatures);
        const bool coarseAvailable=config.reliability.enable && !q.reason.empty();
        c.instances << ','; if (coarseAvailable) c.instances << q.background_samples;
        c.instances << ',' << config.reliability.minBackgroundInliers << ',';
        if (coarseAvailable) c.instances << (q.background_samples<config.reliability.minBackgroundInliers);
        c.instances << ','; if (!q.reason.empty()) c.instances << q.reliable;
        c.instances << ",UNKNOWN,";
        if (p && std::isfinite(p->movingFraction) && p->movingFraction>=0) c.instances << p->movingFraction;
        c.instances << ','; if (p) c.instances << p->association.allowGeometryPair;
        c.instances << ','; if (p) c.instances << p->association.allowStateInheritance;
        c.instances << ',' << coarseAvailable << ',' << config.minDepthMeters << ',' << config.maxDepthMeters << '\n';
    }
    Flush(c.instances);
}
void Stage1Features(const Frame& f,const char* stage,unsigned long sequence,long map) {
    auto& c=Capture(); if (!c.enabled) return;
    if (!f.mbSemanticAnnotated || !f.SemanticMetadataAligned() ||
        f.mvpMapPoints.size()!=size_t(f.N) || f.mvbOutlier.size()!=size_t(f.N)) return;
    const auto fine=ComputeFeaturePolicies(f,FeaturePolicyPhase::FINE,true);
    const auto mapping=ComputeFeaturePolicies(f,FeaturePolicyPhase::MAPPING,true);
    for (int i=0;i<f.N;++i) {
        auto* point=f.mvpMapPoints[i];
        const int observations=point ? point->Observations() : 0;
        const bool bad=point && point->isBad();
        const bool boundary=f.mvSemanticRegion[i]==SemanticRegion::PERSON_BOUNDARY;
        const bool poseAllowed=FeaturePolicyAllows(fine[i],FeaturePolicyPhase::FINE);
        // A review pool only, deliberately without a safety/eligibility claim.
        std::string category="UNAVAILABLE";
        if (c.sequence==sequence && c.map==map && c.frame==long(f.mnId)) {
            const auto found=c.categories.find(f.mvTrackId[i]);
            if (found!=c.categories.end()) category=found->second;
        }
        const bool candidate=point && f.mvSemanticRegion[i]==SemanticRegion::PERSON_INTERIOR &&
            f.mvCurrentB4State[i]==TemporalState::PENDING && category=="RELIABLE_STATIC_WAIT";
        const float depth=i<int(f.mvDepth.size()) ? f.mvDepth[i] : -1.f;
        c.features << sequence << ',' << map << ',' << f.mnId << ',' << f.mTimeStamp << ',' << stage
            << ',' << i << ',' << f.mvInstanceId[i] << ',' << f.mvTrackId[i] << ','
            << int(f.mvSemanticRegion[i]) << ',' << int(f.mvCurrentB4State[i]) << ',' << category << ',';
        if (point) c.features << point->mnId;
        c.features << ',' << observations << ',' << bad << ',' << f.mvbOutlier[i] << ',';
        if (std::isfinite(depth)) c.features << depth;
        c.features << ',';
        if (c.sequence==sequence && c.map==map && c.frame==long(f.mnId))
            c.features << (std::isfinite(depth) && depth>=c.minDepth && depth<=c.maxDepth);
        c.features << ',' << boundary << ",UNKNOWN," << poseAllowed << ','
            << FeaturePolicyAllows(mapping[i],FeaturePolicyPhase::MAPPING) << ',' << candidate << ','
            << bool(point) << ',';
        if (point && f.HasPose() && i<int(f.mvKeysUn.size())) {
            const auto camera=f.GetPose()*point->GetWorldPos();
            if (camera.allFinite() && camera.z()>0)
                c.features << std::hypot(f.fx*camera.x()/camera.z()+f.cx-f.mvKeysUn[i].pt.x,
                    f.fy*camera.y()/camera.z()+f.cy-f.mvKeysUn[i].pt.y);
        }
        const bool masksCurrent=c.sequence==sequence && c.map==map && c.frame==long(f.mnId);
        const cv::Point2f pixel=i<int(f.mvKeys.size()) ? f.mvKeys[i].pt : cv::Point2f(-1,-1);
        const bool finite=std::isfinite(pixel.x) && std::isfinite(pixel.y);
        const int x=finite ? cvRound(pixel.x) : -1, y=finite ? cvRound(pixel.y) : -1;
        const bool maskAvailable=masksCurrent && x>=0 && y>=0 && x<c.rawMask.cols && y<c.rawMask.rows;
        for (const auto* mask:{&c.rawMask,&c.expandedMask,&c.maskBand}) {
            c.features << ','; if (maskAvailable) c.features << bool(mask->at<uchar>(y,x));
        }
        c.features << ',' << c.maskRadius << '\n';
    }
    Flush(c.features);
}
void Stage1Frame(const Frame& f,long acquisitionFrame,double timestamp,unsigned long sequence,long map,
    int incoming,int state,bool relocalized,bool optimizer,bool failed,const KeyFrameDecisionContext& k,bool stage2Active) {
    auto& c=Capture(); if (!c.enabled) return;
    const bool identity=long(f.mnId)==acquisitionFrame && f.mTimeStamp==timestamp;
    const bool pose=identity && f.HasPose() && f.GetPose().matrix().allFinite();
    c.frames << sequence << ',' << map << ',' << acquisitionFrame << ',' << timestamp << ',' << identity
        << ',' << incoming << ',' << state << ',' << (incoming!=state) << ',' << relocalized << ','
        << optimizer << ',' << failed << ',' << k.active << ',' << k.needed << ',' << k.createAttempted
        << ',' << k.created << ',' << k.requiredStaticSupport << ',' << k.finalInliers << ',' << pose;
    if (pose) {
        const auto world=f.GetPose().inverse(); const auto t=world.translation();
        const auto r=world.unit_quaternion();
        c.frames << ',' << t.x() << ',' << t.y() << ',' << t.z() << ','
            << r.x() << ',' << r.y() << ',' << r.z() << ',' << r.w();
    } else c.frames << ",,,,,,,";
    c.frames << (stage2Active ? ",STAGE2_UPSTREAM_SUPPORT" : ",BASELINE_OBSERVE_ONLY") << ",,,,NOT_EVALUATED\n";
    Flush(c.frames);
}
void Stage2CoarseSnapshot(const Frame& f,bool before,unsigned long sequence,long map) {
    auto& c=Capture(); if(!c.enabled) return;
    if(before) {
        if(c.coarseFrame!=long(f.mnId)||c.coarseMap!=map||c.coarseSequence!=sequence||c.coarseTimestamp!=f.mTimeStamp)
            c.coarseAttempt=0;
        c.coarseFrame=f.mnId;c.coarseMap=map;c.coarseSequence=sequence;c.coarseTimestamp=f.mTimeStamp;
        ++c.coarseAttempt;
    }
    const auto stage=std::string(before ? "coarse_optimizer_input_" : "coarse_optimizer_result_")+std::to_string(c.coarseAttempt);
    Stage1Features(f,stage.c_str(),sequence,map);
}
void Stage2Diagnostics(unsigned long sequence,long map,long frame,double timestamp,
    const Stage2SupportStats& s,const Stage2PairDiagnostics& d,const Stage2Config& config) {
    if(!config.record) return;
    auto& c=Capture();
    if(!c.enabled) throw std::runtime_error("Stage2.Record requires ORB_STAGE1_DIAGNOSTIC_DIR");
    if(!c.stage2Frames.is_open()) {
        for(const auto* name:{"stage2_frames.csv","stage2_background_pairs.csv"})
            if(std::ifstream(c.directory+name).good()) throw std::runtime_error("Stage2 refuses existing sidecars");
        c.stage2Frames.open(c.directory+"stage2_frames.csv");
        c.stage2Pairs.open(c.directory+"stage2_background_pairs.csv");
        c.stage2Frames<<std::setprecision(17);
        c.stage2Pairs<<std::setprecision(17);
        c.stage2Frames<<"sequence_id,map_id,frame_id,timestamp,behavior_active,retry_enabled,map_support_enabled,depth_recovery_enabled,reference_guard_enabled,pair_guard_enabled,retry_seeds,retry_projected,retry_comparisons,retry_added,retry_ms,sensor_matches,map_only_matches,sensor_samples,map_only_samples,raw_background_sentinel_inliers,depth_attempted,depth_recovered,depth_missing,depth_sparse,depth_edge,depth_mask,depth_inconsistent,pair_available,previous_frame,previous_timestamp,dt,current_reliable,previous_reliable,consecutive,pair_reason,reference_count,reference_median,reference_sigma,reference_p95,reference_tail_fraction,reference_coverage,reference_cells,reference_depth_bins,reference_accepted,reference_reason,duplicate_previous,duplicate_current\n";
        c.stage2Pairs<<"sequence_id,map_id,frame_id,timestamp,previous_frame,previous_timestamp,map_point_id,previous_u,previous_v,current_u,current_v,previous_depth_m,current_depth_m,residual_x_m,residual_y_m,residual_z_m,residual_m,cell,depth_bin\n";
    }
    c.stage2Frames<<sequence<<','<<map<<','<<frame<<','<<timestamp<<','<<config.ChangesBehavior()
        <<','<<config.backgroundRetry<<','<<config.mapPointSupport<<','<<config.depthRecovery
        <<','<<config.referenceGuard<<','<<config.pairGuard<<','<<s.seeds<<','<<s.projected
        <<','<<s.comparisons<<','<<s.retryAccepted<<','<<s.retryMs<<','<<s.sensorMatches
        <<','<<s.mapOnlyMatches<<','<<s.sensorSamples<<','<<s.mapOnlySamples
        <<','<<s.sentinelInliers<<','<<s.depthAttempted<<','<<s.depthRecovered
        <<','<<s.depthMissing<<','<<s.depthSparse<<','<<s.depthEdge<<','<<s.depthMask<<','<<s.depthInconsistent
        <<','<<d.available<<','<<d.previousFrame<<','<<d.previousTimestamp<<','<<d.dt
        <<','<<d.currentReliable<<','<<d.previousReliable<<','<<d.consecutive<<','<<d.pairReason
        <<','<<d.referenceCount<<','<<d.median<<','<<d.sigma<<','<<d.p95<<','<<d.tailFraction
        <<','<<d.coverage<<','<<d.referenceCells<<','<<d.referenceBins<<','<<d.referenceAccepted
        <<','<<d.referenceReason<<','<<d.duplicatePrevious<<','<<d.duplicateCurrent<<'\n';
    for(const auto& p:d.observations) c.stage2Pairs<<sequence<<','<<map<<','<<frame<<','<<timestamp
        <<','<<d.previousFrame<<','<<d.previousTimestamp<<','<<p.mapPointId
        <<','<<p.previousPixel.x<<','<<p.previousPixel.y<<','<<p.currentPixel.x<<','<<p.currentPixel.y
        <<','<<p.previousDepth<<','<<p.currentDepth<<','<<p.residual[0]<<','<<p.residual[1]<<','<<p.residual[2]
        <<','<<p.norm<<','<<p.cell<<','<<p.depthBin<<'\n';
    Flush(c.stage2Frames); Flush(c.stage2Pairs);
}

}
