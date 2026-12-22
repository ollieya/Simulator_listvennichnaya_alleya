#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vehicle_control {
inline bool controllerFault(bool response_available,bool controllers_ready){return response_available&&!controllers_ready;}
inline double clamp(double x,double lo,double hi){return std::max(lo,std::min(hi,x));}
inline double approach(double from,double to,double step){return from+clamp(to-from,-step,step);}
struct Targets {double left_steer,right_steer,left_rear,right_rear,left_front_free,right_front_free;};
class Geometry {
 public:
  const double length,front_track,rear_track,radius,joint_limit,joint_rate;
  Geometry(double l,double tf,double tr,double r,double limit,double rate)
   :length(l),front_track(tf),rear_track(tr),radius(r),joint_limit(limit),joint_rate(rate){
    if(!(l>0&&tf>0&&tr>0&&r>0&&limit>0&&limit<1.5&&rate>0))throw std::invalid_argument("invalid vehicle dimensions/limits");
  }
  double virtualLimit()const{return std::atan(length*std::tan(joint_limit)/(length+front_track*.5*std::tan(joint_limit)))-1e-9;}
  Targets solve(double speed,double angle)const{
    if(!std::isfinite(speed)||!std::isfinite(angle))throw std::invalid_argument("non-finite drive command");
    angle=clamp(angle,-virtualLimit(),virtualLimit());
    const double k=std::tan(angle)/length;
    const double left=1-k*front_track*.5,right=1+k*front_track*.5;
    return {std::atan2(length*k,left),std::atan2(length*k,right),
       speed*(1-k*rear_track*.5)/radius,speed*(1+k*rear_track*.5)/radius,
       speed*std::hypot(left,length*k)/radius,speed*std::hypot(right,length*k)/radius};
  }
  double steerStep(double from,double to,double dt,double virtual_rate)const{
    to=clamp(to,-virtualLimit(),virtualLimit());
    double candidate=approach(from,to,virtual_rate*dt);const auto a=solve(0,from);
    for(int i=0;i<24;++i){
      const auto b=solve(0,candidate);
      if(std::max(std::abs(b.left_steer-a.left_steer),std::abs(b.right_steer-a.right_steer))<=joint_rate*dt+1e-12)return candidate;
      candidate=(candidate+from)*.5;
    }
    return from;
  }
};
class SpeedRamp {
 public:
  double value=0;
  bool reversing=false;
  double stopped_for=0;
  double step(double requested,double measured,double dt,double acceleration,double deceleration,double stop_speed,double dwell){
    const bool opposing_motion=(requested>0&&measured < -stop_speed)||(requested<0&&measured>stop_speed);
    if(requested*value<0 || opposing_motion)reversing=true;
    if(reversing){
      stopped_for=(std::abs(value)<1e-8&&std::abs(measured)<stop_speed)?stopped_for+dt:0;
      if(stopped_for>=dwell){reversing=false;stopped_for=0;}
      else requested=0;
    }
    const bool braking=std::abs(requested)<std::abs(value)||requested*value<0;
    value=approach(value,requested,(braking?deceleration:acceleration)*dt);
    return value;
  }
  void reset(){value=0;reversing=false;stopped_for=0;}
};
} // namespace vehicle_control
