// SPDX-License-Identifier: GPL-3.0-or-later
// RF2O math regression with synthetic laser ranges, NOT a Gazebo or ROS test.
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include <random>
#include <iostream>
#include <stdexcept>
using V2=Eigen::Vector2d;
struct Segment {V2 a,b;};
double cross(V2 a,V2 b){return a.x()*b.y()-a.y()*b.x();}
sensor_msgs::msg::LaserScan scan(double x,double y,double heading,double time){
 std::vector<Segment> lines={{{-4,-3},{5,-3}},{{5,-3},{5,4}},{{5,4},{-4,4}},{{-4,4},{-4,-3}},
  {{2,.5},{2,1.5}},{{2,1.5},{2.5,1.5}},{{2.5,1.5},{2.5,.5}},{{2.5,.5},{2,.5}},{{-1,1.5},{-.5,2.3}}};
 sensor_msgs::msg::LaserScan s;s.angle_min=-M_PI;s.angle_max=M_PI;
 s.header.stamp=rclcpp::Time(static_cast<int64_t>(time*1e9));s.ranges.resize(720);
 V2 origin(x+.22*std::cos(heading),y+.22*std::sin(heading));
 for(int i=0;i<720;++i){double a=heading-M_PI+2*M_PI*i/719;V2 direction(std::cos(a),std::sin(a));double best=20;
  for(auto l:lines){V2 e=l.b-l.a;double det=cross(direction,e);if(std::abs(det)<1e-9)continue;
   V2 d=l.a-origin;double t=cross(d,e)/det,u=cross(d,direction)/det;
   if(t>0&&u>=0&&u<=1)best=std::min(best,t);}
  s.ranges[i]=float(best);
 }
 return s;
}
int main(int argc,char** argv){rclcpp::init(argc,argv);try{
 rf2o::CLaserOdometry2D engine;rf2o::Pose3d mount=rf2o::Pose3d::Identity();mount.translation().x()=.22;engine.setLaserPose(mount);
 auto first=scan(0,0,0,1);geometry_msgs::msg::Pose p;p.orientation.w=1;engine.init(first,p);
 engine.range_wf=Eigen::Map<const Eigen::MatrixXf>(first.ranges.data(),720,1);engine.createImagePyramid();
 for(int k=1;k<=100;++k){auto s=scan(.01*k,0,.001*k,1+.05*k);engine.current_scan_time=s.header.stamp;
  if(!engine.odometryCalculation(s)||!engine.getPose().matrix().allFinite()||!std::isfinite(engine.lin_speed)||!std::isfinite(engine.ang_speed))throw std::runtime_error("RF2O invalid estimate");}
 auto pose=engine.getPose();double x=pose.translation().x(),y=pose.translation().y(),a=rf2o::getYaw(pose.rotation());
 std::cout<<"RF2O synthetic endpoint: x="<<x<<" y="<<y<<" yaw="<<a<<" expected x=1 y=0 yaw=0.1\n";
 if(std::abs(x-1)>.15||std::abs(y)>.15||std::abs(a-.1)>.06)throw std::runtime_error("RF2O synthetic trajectory outside regression tolerance");
 return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}}
