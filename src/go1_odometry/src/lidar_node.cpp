// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/ros_helpers.hpp"
#include "rf2o_laser_odometry/CLaserOdometry2D.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <memory>
#include <functional>

namespace go1_odom {
class LidarNode:public rclcpp::Node {
 std::unique_ptr<rf2o::CLaserOdometry2D> engine_;
 std::unique_ptr<tf2_ros::Buffer> buffer_;std::unique_ptr<tf2_ros::TransformListener> listener_;
 History<ImuSample> imu_;double previous_=-1,clock_=-1;size_t width_=0;
 rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
 rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
 rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
 rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_;
 void reset(){engine_.reset();previous_=-1;width_=0;}
 void scan(sensor_msgs::msg::LaserScan::ConstSharedPtr input){
  double t=seconds(input->header.stamp),now_s=now().seconds();
  if(clock_>=0&&now_s<clock_-.01){reset();imu_.clear();}clock_=now_s;
  if(!fresh(now_s,t,.2)||t<=previous_||input->ranges.size()<64||input->ranges.size()>4096||
    !std::isfinite(input->angle_increment)||input->angle_increment<=0||
    !std::isfinite(input->range_min)||!std::isfinite(input->range_max)||input->range_max<=input->range_min)return;
  auto im=imu_.nearest(t,.06);if(!im)return;
  auto R=im->orientation.toRotationMatrix();
  double tilt=std::acos(std::clamp(R(2,2),-1.,1.));
  if(tilt>get_parameter("maximum_tilt_rad").as_double()){
   reset();diag(diag_,now(),"go1_t4/lidar",1,"excessive tilt; scan rejected");return;}
  try{
   auto mount=transform(*buffer_,"trunk",input->header.frame_id);
   Eigen::Matrix3d leveled=Eigen::AngleAxisd(-yaw(im->orientation),V3::UnitZ()).toRotationMatrix()*R;
   sensor_msgs::msg::LaserScan s=*input;
   // Reproject endpoints into a horizontal, body-yaw-aligned scan about trunk.
   // This handles modest body tilt and the sensor lever arm, not full 3D SLAM.
   size_t n=input->ranges.size();s.angle_min=-M_PI;s.angle_max=M_PI;s.angle_increment=2*M_PI/(n-1);
   s.ranges.assign(n,0.f);size_t count=0;
   V3 origin=leveled*mount.translation();
   for(size_t i=0;i<n;++i){double r=input->ranges[i];
    if(!std::isfinite(r)||r<input->range_min||r>input->range_max)continue;
    double a=input->angle_min+i*input->angle_increment;
    V3 point=leveled*(mount*V3(r*std::cos(a),r*std::sin(a),0));
    if(std::abs(point.z()-origin.z())>.25)continue;
    double rr=point.head<2>().norm(),angle=std::atan2(point.y(),point.x());
    if(rr<.1||rr>input->range_max+.5)continue;
    int bin=int(std::lround((angle+M_PI)/s.angle_increment));
    if(bin>=0&&size_t(bin)<n&&(s.ranges[bin]==0||rr<s.ranges[bin]))s.ranges[bin]=float(rr);
   }
   // Fill only isolated rasterization holes between nearby returns.
   auto ranges=s.ranges;
   for(size_t i=1;i+1<n;++i)if(ranges[i]==0&&ranges[i-1]>0&&ranges[i+1]>0&&std::abs(ranges[i-1]-ranges[i+1])<.15)
     s.ranges[i]=.5f*(ranges[i-1]+ranges[i+1]);
   for(auto r:s.ranges)if(r>0)++count;
   double fraction=double(count)/n;
   if(fraction<.3){reset();diag(diag_,now(),"go1_t4/lidar",1,"too few valid ranges");return;}
   if(!engine_||n!=width_||t-previous_>.3){
    reset();engine_=std::make_unique<rf2o::CLaserOdometry2D>();
    engine_->setLaserPose(rf2o::Pose3d::Identity());geometry_msgs::msg::Pose initial;initial.orientation.w=1;
    engine_->init(s,initial);
    engine_->range_wf=Eigen::Map<const Eigen::MatrixXf>(s.ranges.data(),n,1);
    engine_->createImagePyramid();width_=n;previous_=t;
    return;
   }
   double dt=t-previous_;auto old=engine_->getPose();engine_->current_scan_time=s.header.stamp;
   if(!engine_->odometryCalculation(s)||!engine_->getPose().matrix().allFinite()||!engine_->cov_odo.allFinite()){
    reset();diag(diag_,now(),"go1_t4/lidar",1,"RF2O numerical failure; reinitializing");return;}
   auto pose=engine_->getPose();Eigen::Isometry3d delta=old.inverse()*pose;
   previous_=t;
   V3 vlevel(delta.translation().x()/dt,delta.translation().y()/dt,0);
   double wz=std::atan2(delta.linear()(1,0),delta.linear()(0,0))/dt;
   if(!vlevel.allFinite()||!std::isfinite(wz)||vlevel.norm()>2.||std::abs(wz)>3.){
    reset();diag(diag_,now(),"go1_t4/lidar",1,"implausible scan increment");return;}
   V3 body=leveled.transpose()*vlevel;
   double sigma=get_parameter("velocity_sigma").as_double()*(1.+tilt*3.+(1.-fraction)*2.);
   geometry_msgs::msg::TwistWithCovarianceStamped out;out.header=s.header;out.header.frame_id="trunk";
   out.twist.twist.linear.x=body.x();out.twist.twist.linear.y=body.y();out.twist.twist.angular.z=wz;
   for(int i=0;i<6;++i)out.twist.covariance[6*i+i]=(i<2||i==5)?sigma*sigma:1e3;
   twist_pub_->publish(out);
   // Debug pose only. The EKF fuses velocities, avoiding a new origin after RF2O resets.
   nav_msgs::msg::Odometry debug;debug.header=s.header;debug.header.frame_id="t4_lidar_origin";debug.child_frame_id="trunk";
   debug.pose.pose.position.x=pose.translation().x();debug.pose.pose.position.y=pose.translation().y();
   debug.pose.pose.orientation=message(Q(pose.rotation()));debug.twist=out.twist;odom_pub_->publish(debug);
   diag(diag_,now(),"go1_t4/lidar",0,"tracking; valid_fraction="+std::to_string(fraction));
  }catch(const std::exception& e){reset();RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"lidar: %s",e.what());}
 }
 public:
 LidarNode():Node("go1_lidar_odometry"){
  declare_parameter("maximum_tilt_rad",.21);declare_parameter("velocity_sigma",.04);
  buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());listener_=std::make_unique<tf2_ros::TransformListener>(*buffer_);
  twist_pub_=create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("/t4/lidar_twist",10);
  odom_pub_=create_publisher<nav_msgs::msg::Odometry>("/t4/lidar_odom",10);
  diag_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",10);
  imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/t4/imu",10,[this](sensor_msgs::msg::Imu::ConstSharedPtr m){Q raw=quaternion(m->orientation);if(!validQuaternion(raw))return;
   try{auto T=transform(*buffer_,"trunk",m->header.frame_id);double t=seconds(m->header.stamp);
    if(!imu_.samples.empty()&&t<imu_.samples.back().time-.1){imu_.clear();reset();}
    imu_.add({t,(raw.normalized()*Q(T.linear()).conjugate()).normalized(),T.linear()*vector(m->angular_velocity)});
   }catch(const std::exception&) {}});
  scan_sub_=create_subscription<sensor_msgs::msg::LaserScan>("/scan",rclcpp::SensorDataQoS(),std::bind(&LidarNode::scan,this,std::placeholders::_1));
 }
};
}
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<go1_odom::LidarNode>());}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
