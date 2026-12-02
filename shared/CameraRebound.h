#pragma once
#include "ServoPCommandPlanner.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace touchpanel::teleop {

// Fixed base +Z retreat, driven only by the controller thread. The caller
// owns live telemetry/Touch/transport gates and issues the returned actions.
// No socket, device lifecycle, or Touch target is part of this policy.
class CameraRebound {
public:
    enum class Phase { Idle, Stopping, Lifting, Finishing };
    enum class Action { None, Send, Stop, Complete, Fault };
    struct Result { Action action=Action::None; Pose6 target{}; const char* reason=""; };
    static constexpr double speedMmPerSec=10.0;
    static constexpr double arrivalMm=0.5;
    static bool validDistance(double mm) {return std::isfinite(mm)&&mm>=1&&mm<=100;}
    Phase phase() const {return m_phase;}
    bool active() const {return m_phase!=Phase::Idle;}
    bool waitingForStop() const {return m_phase==Phase::Stopping||m_phase==Phase::Finishing;}
    const Pose6& lastTarget() const {return m_last;}
    const Pose6& goal() const {return m_goal;}
    void reset() {*this=CameraRebound{};}

    bool begin(double distance,std::int64_t now,std::uint64_t seq) {
        if(active()||!validDistance(distance)||now<0||seq==0)return false;
        m_distance=distance;
        enterStop(Phase::Stopping,now,seq);
        return true; // Caller must request exactly one controlled stop.
    }
    bool acknowledgeStop(std::uint64_t seq) {
        if(!waitingForStop()||m_ack||seq==0)return false;
        m_ack=true;m_seq=std::max(m_seq,seq);m_idleCount=0;
        return true;
    }
    bool acknowledgeSent(const Pose6& target) {
        if(m_phase!=Phase::Lifting||!m_pending||target!=m_candidate)return false;
        m_last=target;m_pending=false;return true;
    }
    Result tick(const Pose6& actual,bool idle,std::uint64_t seq,
                std::int64_t now,std::int64_t tickMs) {
        if(!active())return {};
        if(now<m_phaseAt||tickMs<=0||tickMs>100||seq==0||
           checkServoPWorkspace(actual).code!=ServoPWorkspaceCode::Allowed)
            return fault("invalid_feedback_or_timing");
        if(waitingForStop()) {
            if(now-m_phaseAt>1500)return fault("stop_ack_or_idle_timeout");
            if(!m_ack)return {};
            if(seq>m_seq) {
                m_seq=seq;
                m_idleCount=idle?m_idleCount+1:0;
            } else if(!idle)m_idleCount=0;
            if(m_idleCount<3)return {};
            if(m_phase==Phase::Finishing) {
                if(servoPCartesianDistance(actual,m_goal)>arrivalMm)
                    return fault("stopped_short_of_goal");
                reset();return {Action::Complete};
            }
            // Capture AFTER stop confirmation, never chase the pre-stop pose.
            m_last=actual;m_goal=actual;m_goal[2]+=m_distance;
            if(checkServoPWorkspace(m_goal).code!=ServoPWorkspaceCode::Allowed)
                return fault("rebound_goal_outside_workspace");
            m_phase=Phase::Lifting;m_phaseAt=now;m_progressAt=now;m_progressZ=actual[2];
            return {}; // No motion on the capture tick.
        }
        if(m_pending)return fault("uncommitted_send");
        if(now-m_phaseAt>static_cast<std::int64_t>(m_distance/speedMmPerSec*1000)+5000)
            return fault("rebound_timeout");
        // Keep the retreat close to measured TCP, never integrate an unlimited
        // queue when the arm stalls. No lateral or angular target changes.
        if(servoPCartesianDistance(m_last,actual)>25.0)
            return fault("tracking_error");
        if(actual[2]>m_progressZ+0.2) {m_progressZ=actual[2];m_progressAt=now;}
        if(now-m_progressAt>1500)return fault("rebound_stalled");
        if(m_last==m_goal) {
            if(servoPCartesianDistance(actual,m_goal)<=arrivalMm) {
                enterStop(Phase::Finishing,now,seq);
                return {Action::Stop};
            }
            return {};
        }
        auto next=m_last;
        next[2]=std::min(m_goal[2],m_last[2]+speedMmPerSec*tickMs/1000.0);
        if(servoPCartesianDistance(next,actual)>2.0)return {};
        m_candidate=next;m_pending=true;
        return {Action::Send,next};
    }
private:
    Result fault(const char* why) {return {Action::Fault,{},why};}
    void enterStop(Phase phase,std::int64_t now,std::uint64_t seq) {
        m_phase=phase;m_phaseAt=now;m_seq=seq;m_ack=false;m_idleCount=0;m_pending=false;
    }
    Phase m_phase=Phase::Idle;
    double m_distance=10,m_progressZ=0;
    Pose6 m_last{},m_goal{},m_candidate{};
    bool m_ack=false,m_pending=false;
    unsigned m_idleCount=0;
    std::uint64_t m_seq=0;
    std::int64_t m_phaseAt=0,m_progressAt=0;
};
} // namespace touchpanel::teleop
