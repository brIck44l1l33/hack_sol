// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/ros_helpers.hpp"
#include "go1_odometry/planar_output.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <functional>
namespace go1_odom {
class OutputNode:public rclcpp::Node {
 rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
 rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_;
 std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
 rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
 rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr leg_sub_,lidar_sub_;
 rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr height_sub_;
 rclcpp::TimerBase::SharedPtr timer_;
 bool planar_output_=false;double planar_z_=0.;
 double imu_=-1,legs_=-1,lidar_=-1,height_=-1,output_=-1,clock_=-1;
 void receive(nav_msgs::msg::Odometry::ConstSharedPtr input){
  double t=seconds(input->header.stamp),clock=now().seconds();
  if(clock_>=0&&clock<clock_-.01){output_=imu_=legs_=lidar_=height_=-1;}clock_=clock;
  if(!fresh(clock,t,.2)||t<=output_||input->header.frame_id!="odom"||input->child_frame_id!="trunk")return;
  Q q=quaternion(input->pose.pose.orientation);
  auto& p=input->pose.pose.position;
  bool finite=validQuaternion(q)&&std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&
   vector(input->twist.twist.linear).allFinite()&&vector(input->twist.twist.angular).allFinite();
  for(auto v:input->pose.covariance)finite=finite&&std::isfinite(v);
  for(auto v:input->twist.covariance)finite=finite&&std::isfinite(v);
  if(!finite){RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),1000,"invalid EKF output rejected");return;}
  auto m=*input;m.pose.pose.orientation=message(q);
  if(!fresh(clock,imu_,.5)&&!fresh(clock,legs_,.5)&&!fresh(clock,lidar_,.5))
   for(int i=0;i<6;++i){m.pose.covariance[6*i+i]=std::max(10.,m.pose.covariance[6*i+i]);m.twist.covariance[6*i+i]=std::max(10.,m.twist.covariance[6*i+i]);}
  if(!fresh(clock,height_,.3)){
   double age=height_>0?std::max(0.,clock-height_):1.;
   m.pose.covariance[14]=std::max(m.pose.covariance[14],std::pow(.1+.5*age,2));
   m.twist.covariance[14]=std::max(m.twist.covariance[14],.25);
  }
  if(!projectPlanarOutput(m,planar_output_,planar_z_))return;
  geometry_msgs::msg::TransformStamped transform;odometryTransform(m,transform);
  pub_->publish(m);tf_->sendTransform(transform);output_=t;
 }
 public:
 OutputNode():Node("go1_odometry_output"){
  planar_output_=declare_parameter("planar_output",false);
  planar_z_=declare_parameter("planar_z",0.);
  if(!std::isfinite(planar_z_))throw std::runtime_error("planar_z must be finite");
  pub_=create_publisher<nav_msgs::msg::Odometry>("/odom",10);
  diag_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",10);
  tf_=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  sub_=create_subscription<nav_msgs::msg::Odometry>("/t4/filtered",10,std::bind(&OutputNode::receive,this,std::placeholders::_1));
  imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/t4/imu",10,[this](sensor_msgs::msg::Imu::ConstSharedPtr m){imu_=seconds(m->header.stamp);});
  leg_sub_=create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>("/t4/leg_twist",10,[this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m){legs_=seconds(m->header.stamp);});
  lidar_sub_=create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>("/t4/lidar_twist",10,[this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m){lidar_=seconds(m->header.stamp);});
  height_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/t4/body_height",10,[this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m){
   if(m->header.frame_id=="odom"&&std::isfinite(m->pose.pose.position.z)&&std::isfinite(m->pose.covariance[14])&&m->pose.covariance[14]>=0)
    height_=seconds(m->header.stamp);
  });
  timer_=rclcpp::create_timer(get_node_base_interface(),get_node_timers_interface(),get_clock(),rclcpp::Duration(std::chrono::seconds(1)),[this]{double t=now().seconds();
   bool out=fresh(t,output_,.15),im=fresh(t,imu_),le=fresh(t,legs_),li=fresh(t,lidar_),he=fresh(t,height_,.3);
   int level=(!out||(!im&&!le&&!li))?2:((!im||!le||!li)?1:0);
   diag(diag_,now(),"go1_t4/output",level,"IMU="+std::to_string(im)+" legs="+std::to_string(le)+" lidar="+std::to_string(li)+" height="+std::to_string(he)+" output="+std::to_string(out)+" planar_output="+std::to_string(planar_output_)+" planar_z="+std::to_string(planar_z_));
   diag(diag_,now(),"go1_t4/vertical",he?0:(!fresh(t,height_,1.)?2:1),
    he?"supported height input fresh; actual z fusion/source: see go1_t4/inekf":"supported height input unavailable; vertical observability: see go1_t4/inekf");});
 }
};
}
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<go1_odom::OutputNode>());}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
