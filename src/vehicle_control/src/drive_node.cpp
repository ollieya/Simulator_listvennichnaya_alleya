#include <ros/ros.h>
#include <ackermann_msgs/AckermannDriveStamped.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <std_srvs/Empty.h>
#include <controller_manager_msgs/ListControllers.h>
#include <controller_manager_msgs/SwitchController.h>
#include <controller_manager_msgs/LoadController.h>
#include <controller_manager_msgs/UnloadController.h>
#include <vehicle_control/control_core.hpp>
#include <mutex>
#include <memory>
#include <sstream>
#include <set>
#include <map>

using vehicle_control::Geometry;
class DriveNode {
 ros::NodeHandle nh_,priv_{"~"};std::mutex mutex_,monitor_mutex_;
 std::unique_ptr<Geometry> geometry_;
 ros::Subscriber cmd_sub_,state_sub_;ros::Publisher steer_l_,steer_r_,rear_l_,rear_r_,status_pub_,limited_pub_,targets_pub_;
 ros::ServiceServer stop_service_,reset_service_;ros::ServiceClient manager_;ros::WallTimer monitor_;
 const std::vector<std::string> joints_={"front_left_steering_joint","front_right_steering_joint","front_left_wheel_joint","front_right_wheel_joint","rear_left_wheel_joint","rear_right_wheel_joint"};
 const std::map<std::string,std::string> required_={{"front_left_steering_drive","front_left_steering_joint"},{"front_right_steering_drive","front_right_steering_joint"},{"rear_left_velocity","rear_left_wheel_joint"},{"rear_right_velocity","rear_right_wheel_joint"},{"joint_state_controller",""}};
 double forward_,reverse_,acceleration_,deceleration_,timeout_,state_timeout_,steer_rate_,pause_timeout_,stop_speed_,dwell_;
 bool estop_=false,command_valid_=false,state_valid_=false,controllers_ready_=false,need_zero_=true;
 bool ever_ready_=false,controller_fault_halted_=false;
 bool state_reset_pending_=false;
 double desired_v_=0,desired_a_=0,measured_v_=0,steering_=0;
 ros::WallTime last_command_,last_state_,last_monitor_;ros::Time last_state_stamp_;
 vehicle_control::SpeedRamp ramp_;
 std::string last_reason_;
 double param(const std::string& name){double value;if(!priv_.getParam(name,value)||!std::isfinite(value)||value<=0)throw std::runtime_error("missing/invalid positive parameter: "+priv_.resolveName(name));return value;}
 double vehicle(const std::string& name){double value;if(!nh_.getParam("model_parameters/"+name,value)||!std::isfinite(value)||value<=0)throw std::runtime_error("missing/invalid model parameter: "+name);return value;}
 void invalidate(){command_valid_=false;desired_v_=0;need_zero_=true;}
 void command(const ackermann_msgs::AckermannDriveStamped::ConstPtr& m){
  std::lock_guard<std::mutex> lock(mutex_);
  const auto& d=m->drive;
  if(!std::isfinite(d.speed)||!std::isfinite(d.steering_angle)||!std::isfinite(d.acceleration)||!std::isfinite(d.jerk)||!std::isfinite(d.steering_angle_velocity)){
    invalidate();ROS_ERROR_THROTTLE(1,"Rejected NaN/Inf command; braking and zero-command rearm required");return;
  }
  const auto now=ros::Time::now();
  if(!m->header.stamp.isZero() && ((now-m->header.stamp).toSec()>timeout_||(m->header.stamp-now).toSec()>.1)){
    invalidate();ROS_WARN_THROTTLE(1,"Rejected stale/future command stamp");return;
  }
  if(estop_)return;
  if(need_zero_){
    if(std::abs(d.speed)>1e-6)return;
    need_zero_=false;
  }
  desired_v_=vehicle_control::clamp(d.speed,-reverse_,forward_);
  desired_a_=vehicle_control::clamp(d.steering_angle,-geometry_->virtualLimit(),geometry_->virtualLimit());
  last_command_=ros::WallTime::now();command_valid_=true;
 }
 void state(const sensor_msgs::JointState::ConstPtr& m){
  std::lock_guard<std::mutex> lock(mutex_);
  std::map<std::string,size_t> index;for(size_t i=0;i<m->name.size();++i)index[m->name[i]]=i;
  for(const auto& name:joints_){
    auto found=index.find(name);
    if(found==index.end()||found->second>=m->position.size()||found->second>=m->velocity.size()||!std::isfinite(m->position[found->second])||!std::isfinite(m->velocity[found->second])){
      state_valid_=false;invalidate();ROS_ERROR_THROTTLE(1,"Invalid/incomplete joint_states; braking");return;
    }
  }
  const auto now=ros::Time::now();
  if(m->header.stamp.isZero()||std::abs((now-m->header.stamp).toSec())>state_timeout_){state_valid_=false;invalidate();ROS_WARN_THROTTLE(1,"Rejected joint_states timestamp: age %.3f s",(now-m->header.stamp).toSec());return;}
  measured_v_=geometry_->radius*.5*(m->velocity[index[joints_[4]]]+m->velocity[index[joints_[5]]]);
  last_state_=ros::WallTime::now();last_state_stamp_=m->header.stamp;state_valid_=true;
 }
 void monitor(const ros::WallTimerEvent&){
  std::unique_lock<std::mutex> monitor_lock(monitor_mutex_,std::try_to_lock);if(!monitor_lock.owns_lock())return;
  bool reset_state=false;
  {std::lock_guard<std::mutex> lock(mutex_);reset_state=state_reset_pending_;state_reset_pending_=false;}
  if(reset_state){
    controller_manager_msgs::SwitchController stop_state;stop_state.request.stop_controllers={"joint_state_controller"};stop_state.request.strictness=2;stop_state.request.start_asap=true;stop_state.request.timeout=.5;
    controller_manager_msgs::UnloadController unload;unload.request.name="joint_state_controller";
    controller_manager_msgs::LoadController load;load.request.name="joint_state_controller";
    controller_manager_msgs::SwitchController start_state;start_state.request.start_controllers={"joint_state_controller"};start_state.request.strictness=2;start_state.request.start_asap=true;start_state.request.timeout=.5;
    const auto service=[&](const std::string& name){return nh_.resolveName("controller_manager/"+name);};
    const bool ok=ros::service::call(service("switch_controller"),stop_state)&&stop_state.response.ok&&ros::service::call(service("unload_controller"),unload)&&unload.response.ok&&ros::service::call(service("load_controller"),load)&&load.response.ok&&ros::service::call(service("switch_controller"),start_state)&&start_state.response.ok;
    if(ok)ROS_WARN("Simulation clock rewound: reinitialized the single joint_state_controller; fresh zero command required");
    else ROS_ERROR("Cannot reinitialize joint_state_controller after clock rewind; motion remains inhibited");
  }
  controller_manager_msgs::ListControllers request;bool ready=manager_.call(request);const bool manager_available=ready;std::set<std::string> seen,claimed;std::map<std::string,std::string> owners;
  if(ready){
    for(const auto& c:request.response.controller){
      if(c.state!="running")continue;
      seen.insert(c.name);
      // Reject holders of passive front wheel joints and conflicting resource owners.
      for(const auto& group:c.claimed_resources){
        if(group.hardware_interface.find("JointState")!=std::string::npos)continue;
        for(const auto& resource:group.resources){
          if(resource==joints_[2]||resource==joints_[3]||!claimed.insert(resource).second)ready=false;
          owners[resource]=c.name;
        }
      }
    }
    for(const auto& expected:required_)if(!seen.count(expected.first)||(!expected.second.empty()&&owners[expected.second]!=expected.first))ready=false;
  }
  bool recover=false;
  {
    std::lock_guard<std::mutex> lock(mutex_);controllers_ready_=ready;last_monitor_=ros::WallTime::now();
    if(ready)ever_ready_=true;
    else {
      invalidate();
      if(ever_ready_&&vehicle_control::controllerFault(manager_available,ready)){
        estop_=true;recover=!controller_fault_halted_;
      }
      if(!manager_available)ROS_WARN_THROTTLE(2,"Controller status unavailable: braking until a valid response; no confirmed actuator fault");
    }
  }
  if(recover){
    // A stopped effort controller can leave its last hardware torque in place.
    // Restart only the missing required controllers: starting() resets their
    // velocity commands/PID, so they brake to zero. Keep emergency stop latched.
    std_msgs::Float64 zero;zero.data=0;rear_l_.publish(zero);rear_r_.publish(zero);
    controller_manager_msgs::SwitchController sw;
    for(const auto& expected:required_)if(!seen.count(expected.first))sw.request.start_controllers.push_back(expected.first);
    sw.request.strictness=2;sw.request.start_asap=true;sw.request.timeout=.5;
    const bool repaired=!sw.request.start_controllers.empty()&&ros::service::call(nh_.resolveName("controller_manager/switch_controller"),sw)&&sw.response.ok;
    if(repaired)ROS_ERROR("Controller loss recovered at zero command; emergency stop remains latched, explicit reset required");
    else{
      std_srvs::Empty pause;ros::service::call("/gazebo/pause_physics",pause);
      std::lock_guard<std::mutex> lock(mutex_);controller_fault_halted_=true;
      ROS_ERROR("Cannot restore required actuator controllers; simulation paused as a last resort. Restore controllers before explicit reset.");
    }
  }
 }
 bool stop(std_srvs::Trigger::Request&,std_srvs::Trigger::Response& response){
  std::lock_guard<std::mutex> lock(mutex_);estop_=true;invalidate();response.success=true;response.message="Emergency stop latched; physical torque braking, explicit reset required";return true;
 }
 bool reset(std_srvs::Trigger::Request&,std_srvs::Trigger::Response& response){
  std::lock_guard<std::mutex> lock(mutex_);
  if(!controllers_ready_||!state_valid_||(ros::WallTime::now()-last_state_).toSec()>state_timeout_||std::abs(measured_v_)>stop_speed_){response.success=false;response.message="Reset rejected: restore controllers/states and wait for physical braking";return true;}
  estop_=false;controller_fault_halted_=false;invalidate();response.success=true;response.message="Reset acknowledged; send zero speed, then a fresh motion command";return true;
 }
 void actuate(double v,double a){
  const auto t=geometry_->solve(v,a);std_msgs::Float64 msg;
  msg.data=t.left_steer;steer_l_.publish(msg);msg.data=t.right_steer;steer_r_.publish(msg);
  msg.data=t.left_rear;rear_l_.publish(msg);msg.data=t.right_rear;rear_r_.publish(msg);
  sensor_msgs::JointState target;target.header.stamp=ros::Time::now();target.name={joints_[0],joints_[1],joints_[4],joints_[5]};target.position={t.left_steer,t.right_steer,0,0};target.velocity={0,0,t.left_rear,t.right_rear};targets_pub_.publish(target);
  ackermann_msgs::AckermannDriveStamped limited;limited.header.stamp=ros::Time::now();limited.header.frame_id="rear_axle_reference";limited.drive.speed=v;limited.drive.steering_angle=a;limited_pub_.publish(limited);
 }
 public:
 DriveNode(){
  geometry_.reset(new Geometry(vehicle("wheelbase"),vehicle("front_track"),vehicle("rear_track"),vehicle("wheel_radius"),vehicle("steering_limit"),vehicle("steering_rate")));
  forward_=param("forward_limit");reverse_=param("reverse_limit");acceleration_=param("acceleration_limit");deceleration_=param("deceleration_limit");timeout_=param("command_timeout");state_timeout_=param("state_timeout");steer_rate_=param("steering_rate_limit");pause_timeout_=param("pause_detection_timeout");stop_speed_=param("reverse_stop_speed");dwell_=param("reverse_dwell");
  steer_l_=nh_.advertise<std_msgs::Float64>("front_left_steering_drive/command",1);steer_r_=nh_.advertise<std_msgs::Float64>("front_right_steering_drive/command",1);
  rear_l_=nh_.advertise<std_msgs::Float64>("rear_left_velocity/command",1);rear_r_=nh_.advertise<std_msgs::Float64>("rear_right_velocity/command",1);
  limited_pub_=nh_.advertise<ackermann_msgs::AckermannDriveStamped>("limited_command",1);targets_pub_=nh_.advertise<sensor_msgs::JointState>("actuator_targets",1);status_pub_=nh_.advertise<std_msgs::String>("control_status",1,true);
  cmd_sub_=nh_.subscribe("/cmd_drive",1,&DriveNode::command,this);state_sub_=nh_.subscribe("joint_states",1,&DriveNode::state,this);
  stop_service_=nh_.advertiseService("emergency_stop",&DriveNode::stop,this);reset_service_=nh_.advertiseService("reset_emergency_stop",&DriveNode::reset,this);
  manager_=nh_.serviceClient<controller_manager_msgs::ListControllers>("controller_manager/list_controllers");monitor_=nh_.createWallTimer(ros::WallDuration(.25),&DriveNode::monitor,this);
  ROS_INFO("Rear-axle speed reference; forward +X, steering left +; virtual steering limit %.6f rad",geometry_->virtualLimit());
 }
 void run(){
  ros::AsyncSpinner spinner(3);spinner.start();ros::WallRate rate(100);
  auto last_ros=ros::Time::now();auto last_clock_wall=ros::WallTime::now();bool paused=false,was_healthy=false;
  while(ros::ok()){
   const auto wall=ros::WallTime::now();const auto now=ros::Time::now();double dt=(now-last_ros).toSec();
   std::unique_lock<std::mutex> lock(mutex_);
   const bool backwards=dt<0;
   if(dt>0||backwards)last_clock_wall=wall;
   const bool no_clock=now.isZero()||(wall-last_clock_wall).toSec()>pause_timeout_;
   const bool resuming=paused&&!no_clock&&dt>0;
   if(no_clock||resuming||backwards){invalidate();ramp_.reset();if(backwards){steering_=0;state_reset_pending_=true;}}
   paused=no_clock;last_ros=now;dt=vehicle_control::clamp(dt,0,.05);
   const bool healthy=!paused&&!backwards&&state_valid_&&(wall-last_state_).toSec()<state_timeout_&&std::abs((now-last_state_stamp_).toSec())<state_timeout_&&controllers_ready_&&(wall-last_monitor_).toSec()<.8;
   if(healthy!=was_healthy){invalidate();if(!healthy)ramp_.reset();was_healthy=healthy;}
   const bool fresh=command_valid_&&(wall-last_command_).toSec()<=timeout_;
   std::string reason;
   if(!healthy)reason=paused?"paused_or_no_clock":"controller_or_joint_state_fault";
   else if(estop_)reason="emergency_stop";
   else if(need_zero_)reason="await_zero_rearm";
   else if(!fresh)reason="command_timeout_braking";
   else reason="active";
   if(command_valid_&&!fresh){command_valid_=false;desired_v_=0;}
   const double target=healthy&&!estop_&&fresh&&!need_zero_?desired_v_:0;
   double speed=0;
   if(healthy)speed=ramp_.step(target,measured_v_,dt,acceleration_,deceleration_,stop_speed_,dwell_);
   else ramp_.reset();
   if(healthy&&fresh&&!estop_&&!need_zero_)steering_=geometry_->steerStep(steering_,desired_a_,dt,steer_rate_);
   actuate(speed,steering_);
   std_msgs::String status;std::ostringstream text;text<<"mode="<<reason<<" estop="<<estop_<<" rearm="<<need_zero_<<" speed_target="<<speed<<" steering_target="<<steering_<<" wheel_speed_estimate="<<measured_v_<<" reversing="<<ramp_.reversing;
   if(!healthy)text<<" state_valid="<<state_valid_<<" state_wall_age="<<(wall-last_state_).toSec()<<" state_stamp_age="<<(now-last_state_stamp_).toSec()<<" controllers_ready="<<controllers_ready_<<" monitor_wall_age="<<(wall-last_monitor_).toSec();
   status.data=text.str();status_pub_.publish(status);
   if(reason!=last_reason_){ROS_INFO_STREAM(status.data);last_reason_=reason;}
   lock.unlock();
   rate.sleep();
  }
  actuate(0,steering_);
 }
};
int main(int argc,char** argv){ros::init(argc,argv,"shuttle_drive");try{DriveNode node;node.run();}catch(const std::exception& e){ROS_FATAL("%s",e.what());return 1;}return 0;}
