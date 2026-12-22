#include <vehicle_control/control_core.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using namespace vehicle_control;
int main(int argc,char** argv){
 assert(argc==7);Geometry g(std::stod(argv[1]),std::stod(argv[2]),std::stod(argv[3]),std::stod(argv[4]),std::stod(argv[5]),std::stod(argv[6]));
 const auto zero=g.solve(1,0);assert(zero.left_steer==0&&zero.right_steer==0);assert(std::abs(zero.left_rear-1/g.radius)<1e-12);
 for(double v:{-0.5,0.,2.})for(int i=-100;i<=100;++i){
  const double a=g.virtualLimit()*i/100;const auto t=g.solve(v,a);assert(std::abs(t.left_steer)<=g.joint_limit+1e-8&&std::abs(t.right_steer)<=g.joint_limit+1e-8);
  if(a>0){assert(t.left_steer>t.right_steer);assert(std::abs(t.left_rear)<=std::abs(t.right_rear));}
  if(a<0){assert(t.left_steer>t.right_steer);assert(std::abs(t.right_steer)>std::abs(t.left_steer));assert(std::abs(t.left_rear)>=std::abs(t.right_rear));}
  assert(t.left_rear*v>=0&&t.right_rear*v>=0);
  if(std::abs(a)>1e-6){const double cotl=1/std::tan(t.left_steer),cotr=1/std::tan(t.right_steer);assert(std::abs(cotr-cotl-g.front_track/g.length)<1e-8);}
 }
 assert(std::abs(g.solve(1,100).left_steer-g.joint_limit)<1e-7);
 bool rejected=false;try{g.solve(std::numeric_limits<double>::quiet_NaN(),0);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
 double angle=0;for(int i=0;i<1000;++i){const auto prev=g.solve(0,angle);angle=g.steerStep(angle,g.virtualLimit(),.01,.8);const auto now=g.solve(0,angle);assert(std::abs(now.left_steer-prev.left_steer)<=g.joint_rate*.01+1e-9);}
 SpeedRamp ramp;for(int i=0;i<100;++i)ramp.step(2,ramp.value,.01,.5,1,.02,.2);assert(std::abs(ramp.value-.5)<1e-8);
 bool saw_zero=false;for(int i=0;i<150;++i){ramp.step(-.5,ramp.value,.01,.5,1,.02,.2);if(ramp.value==0)saw_zero=true;if(ramp.value<0)assert(saw_zero);}assert(ramp.value<0);
 ramp.value=1;for(int i=0;i<200;++i)ramp.step(-.5,.4,.01,.5,1,.02,.2);assert(ramp.value==0&&ramp.reversing);
 ramp.reset();for(int i=0;i<20;++i)ramp.step(.4,-.003,.01,.5,1,.02,.2);assert(!ramp.reversing&&ramp.value>.09);
 std::cout<<"PASS Ackermann straight/left/right/extremes/reverse/NaN, physical steering rates, acceleration and measured-stop reversal\n";
}
