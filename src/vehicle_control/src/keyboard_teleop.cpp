#include <ros/ros.h>
#include <ackermann_msgs/AckermannDriveStamped.h>
#include <std_srvs/Trigger.h>
#include <termios.h>
#include <unistd.h>
#include <poll.h>
#include <csignal>
#include <atomic>
#include <cstdio>
#include <stdexcept>
#include <vehicle_control/control_core.hpp>

static volatile std::sig_atomic_t exiting=0;
static void interrupted(int){exiting=1;}
class Terminal {
 termios original_{};bool active_=false;
 public:
 Terminal(){
  if(!isatty(STDIN_FILENO)||tcgetattr(STDIN_FILENO,&original_)<0)throw std::runtime_error("Run in an interactive terminal, not through roslaunch");
  termios raw=original_;raw.c_lflag&=~(ICANON|ECHO);raw.c_cc[VMIN]=0;raw.c_cc[VTIME]=0;
  if(tcsetattr(STDIN_FILENO,TCSANOW,&raw)<0)throw std::runtime_error("Cannot configure terminal");
  active_=true;
 }
 ~Terminal(){if(active_)tcsetattr(STDIN_FILENO,TCSANOW,&original_);}
};
int main(int argc,char** argv){
 ros::init(argc,argv,"keyboard_teleop",ros::init_options::NoSigintHandler);
 std::signal(SIGINT,interrupted);std::signal(SIGTERM,interrupted);std::signal(SIGHUP,interrupted);
 try{
  Terminal terminal;ros::NodeHandle nh,priv("~");
  double forward,reverse,lease,step;
  priv.param("forward_speed",forward,1.0);priv.param("reverse_speed",reverse,.3);priv.param("input_lease",lease,.35);priv.param("steering_step",step,.07);
  if(!(forward>0&&reverse>0&&lease>0&&lease<.5&&step>0))throw std::runtime_error("Invalid teleop parameters");
  std::string vehicle_ns;priv.param<std::string>("vehicle_namespace",vehicle_ns,"/shuttle");
  auto model=[&](const std::string& key){double value;if(!nh.getParam(vehicle_ns+"/model_parameters/"+key,value))throw std::runtime_error("Start shuttle_drive.launch before teleop; missing model parameter "+key);return value;};
  vehicle_control::Geometry geometry(model("wheelbase"),model("front_track"),model("rear_track"),model("wheel_radius"),model("steering_limit"),model("steering_rate"));
  auto pub=nh.advertise<ackermann_msgs::AckermannDriveStamped>("/cmd_drive",1);
  auto stop=nh.serviceClient<std_srvs::Trigger>(vehicle_ns+"/emergency_stop");
  auto reset=nh.serviceClient<std_srvs::Trigger>(vehicle_ns+"/reset_emergency_stop");
  std::puts("W/S forward/reverse | A/D left/right | C center | Space stop | E emergency | R reset | Q/Ctrl+C exit");
  std::printf("Hold/repeat keys. Input lease %.2f s; no activity -> stop. W %.2f m/s, S -%.2f m/s.\n",lease,forward,reverse);
  double v=0,a=0;auto activity=ros::WallTime::now();auto next=activity;auto display=activity;
  while(ros::ok()&&!exiting){
   pollfd fd{STDIN_FILENO,POLLIN,0};const int count=poll(&fd,1,20);
   if(count>0&&(fd.revents&(POLLHUP|POLLERR)))break;
   if(count>0&&(fd.revents&POLLIN)){
    char c=0;if(read(STDIN_FILENO,&c,1)==1){
     bool motion_activity=true;
     switch(c){
      case 'w':case 'W':v=forward;break;
      case 's':case 'S':v=-reverse;break;
      case 'a':case 'A':a+=step;break;
      case 'd':case 'D':a-=step;break;
      case 'c':case 'C':a=0;break;
      case ' ':v=0;break;
      case 'e':case 'E':{v=0;std_srvs::Trigger srv;if(!stop.call(srv))ROS_ERROR("Emergency stop service unavailable; timeout stop remains active");else ROS_WARN_STREAM(srv.response.message);break;}
      case 'r':case 'R':{v=0;std_srvs::Trigger srv;if(!reset.call(srv))ROS_ERROR("Reset service unavailable");else ROS_INFO_STREAM(srv.response.message);break;}
      case 'q':case 'Q':exiting=1;v=0;break;
      default:motion_activity=false;break;
     }
     a=vehicle_control::clamp(a,-geometry.virtualLimit(),geometry.virtualLimit());
     if(motion_activity)activity=ros::WallTime::now();
    }
   }
   const auto now=ros::WallTime::now();if((now-activity).toSec()>lease)v=0;
   if(now>=next){ackermann_msgs::AckermannDriveStamped m;m.header.stamp=ros::Time::now();m.drive.speed=v;m.drive.steering_angle=a;pub.publish(m);next=now+ros::WallDuration(.05);}
   if((now-display).toSec()>.1){std::printf("\rTarget speed %+.2f m/s, virtual steering %+.3f rad   ",v,a);std::fflush(stdout);display=now;}
   ros::spinOnce();
  }
  for(int i=0;i<5&&ros::ok();++i){ackermann_msgs::AckermannDriveStamped m;m.header.stamp=ros::Time::now();m.drive.speed=0;m.drive.steering_angle=a;pub.publish(m);ros::WallDuration(.02).sleep();}
  std::puts("\nStop requested; terminal restored.");ros::shutdown();
 }catch(const std::exception& e){ROS_ERROR("%s",e.what());return 1;}
 return 0;
}
