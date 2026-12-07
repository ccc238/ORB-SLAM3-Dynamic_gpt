// Diagnostic fixed-evidence replay. Links the unchanged production B4 machine.
#include "B4TemporalStateMachine.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace ORB_SLAM3;
int main(int argc,char** argv) {
    try {
        if(argc!=2)throw std::runtime_error("usage: replay_pending_evidence baseline|static_enter_1|static_enter_3|expiry_off");
        B4Config c;
        if(!(std::cin>>c.staticEnterCount>>c.dynamicEnterCount>>c.dynamicRecoveryCount>>c.trackTTL
            >>c.evidenceExpiryEnable>>c.maxEvidenceGapSeconds>>c.maxStaticAgeSeconds>>c.revokeStaticOnAmbiguous))
            throw std::runtime_error("Missing B4 configuration header");
        const std::string scenario=argv[1];
        if(scenario=="static_enter_1")c.staticEnterCount=1;
        else if(scenario=="static_enter_3")c.staticEnterCount=3;
        else if(scenario=="expiry_off")c.evidenceExpiryEnable=false;
        else if(scenario!="baseline")throw std::runtime_error("Unknown replay scenario");
        B4TemporalStateMachine machine(c);
        long frame,epoch,lastEpoch=-1;double timestamp;int removed,reset,count;
        std::cout<<std::setprecision(17)
            <<"frame_id,instance_id,track_id,current_state,previous_state,static_count,dynamic_count,recovery_count,"
              "transition_reason,counter_expired,counters_reset,static_state_expired,expiry_reason,evidence_age_seconds,evidence_type\n";
        while(std::cin>>frame>>timestamp>>epoch>>removed>>reset>>count) {
            if(lastEpoch>=0 && lastEpoch!=epoch)machine.Reset();lastEpoch=epoch;
            for(int i=0,id;i<removed;++i) {if(!(std::cin>>id))throw std::runtime_error("Truncated removed IDs");machine.RemoveTrack(id);}
            for(int i=0,id;i<reset;++i) {if(!(std::cin>>id))throw std::runtime_error("Truncated reset IDs");machine.ResetTrackEvidence(id);}
            std::vector<B3FusionResult> instances;
            std::unordered_map<int,InstanceAssociationResult> associations;
            for(int i=0;i<count;++i) {
                B3FusionResult r;InstanceAssociationResult a;int geometry,category;
                if(!(std::cin>>r.instance_id>>r.track_id>>geometry>>category>>r.fusion_reliable
                    >>r.semantic_dynamic_prior>>r.semantic_class_id>>a.allowStateInheritance>>a.allowGeometryPair))
                    throw std::runtime_error("Truncated instance evidence");
                r.geometry_state=static_cast<GeometryState>(geometry);r.fusion_category=static_cast<B3FusionCategory>(category);
                instances.push_back(r);associations.emplace(r.track_id,a);
            }
            for(const auto& r:machine.Process(frame,timestamp,instances,800,&associations)) {
                if(r.instanceId<0)continue;
                std::cout<<frame<<','<<r.instanceId<<','<<r.trackId<<','<<B4MotionStateName(r.state)<<','
                    <<B4MotionStateName(r.previousState)<<','<<r.nStatic<<','<<r.nDynamic<<','<<r.nRecovery<<','
                    <<r.reasonCode<<','<<r.counterExpired<<','<<r.countersReset<<','<<r.staticStateExpired<<','
                    <<r.expiryReason<<','<<r.evidenceAgeSeconds<<','<<B4EvidenceTypeName(r.evidenceType)<<'\n';
            }
        }
        if(!std::cin.eof())throw std::runtime_error("Invalid replay protocol");
    }catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
