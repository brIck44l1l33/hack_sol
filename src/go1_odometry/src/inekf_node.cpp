// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/ros_helpers.hpp"
#include "go1_odometry/contact_kinematics.hpp"
#include "go1_odometry/inekf_core.hpp"
#include <sensor_msgs/msg/joint_state.hpp>
#include <gazebo_msgs/msg/contacts_state.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <map>
#include <chrono>
#include <sstream>

namespace go1_odom {
class InvariantNode:public rclcpp::Node {
  struct Pending {double time=0;std::optional<Q> orientation;std::optional<V3> omega,acceleration;double variance=.01;};
  std::map<int64_t,Pending> pending_;
  History<JointSample> joints_;History<ImuSample> imu_;
  std::array<History<ContactSample>,4> contacts_;
  Geometry geometry_;ContactKinematicsConfig contact_config_;
  DorabConfig config_;std::unique_ptr<DorabTimeline> timeline_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr output_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr acceleration_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr lidar_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr height_sub_;
  std::array<rclcpp::Subscription<gazebo_msgs::msg::ContactsState>::SharedPtr,4> contact_subs_;
  rclcpp::TimerBase::SharedPtr timer_,diagnostic_timer_;
  double delay_=.02,previous_clock_=-1,last_kinematics_=-1,last_output_=-1;
  uint64_t rejected_=0,unpaired_=0;double acceleration_received_=-1;
  static int64_t key(const builtin_interfaces::msg::Time& t){return int64_t(t.sec)*1000000000LL+t.nanosec;}
  void clockCheck(){
    double t=now().seconds();
    if(previous_clock_>=0&&t<previous_clock_-.01)throw std::runtime_error("clock reset: restart a fresh T4 pair");
    previous_clock_=t;
  }
  void insert(const DorabEvent& e){
    try{timeline_->insert(e);}catch(const std::exception& error){
      ++rejected_;RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"InEKF event rejected: %s",error.what());
    }
  }
  void pair(int64_t k){
    auto it=pending_.find(k);
    if(it!=pending_.end()&&it->second.orientation&&it->second.omega&&it->second.acceleration){
      auto& sample=it->second;DorabEvent e;e.time=sample.time;e.kind=DorabEventKind::Imu;
      e.orientation=*sample.orientation;e.omega=*sample.omega;e.acceleration=*sample.acceleration;
      e.acceleration_variance=sample.variance;insert(e);pending_.erase(it);
    }
    double oldest=now().seconds()-.2;
    while(!pending_.empty()&&(pending_.size()>512||pending_.begin()->second.time<oldest)){
      pending_.erase(pending_.begin());++unpaired_;
    }
  }
  void imu(sensor_msgs::msg::Imu::ConstSharedPtr msg){
    clockCheck();double t=seconds(msg->header.stamp);Q raw=quaternion(msg->orientation);V3 omega=vector(msg->angular_velocity);
    if(!fresh(now().seconds(),t,.3)||!validQuaternion(raw)||!omega.allFinite()||msg->orientation_covariance[0]<0){++rejected_;return;}
    try{
      auto mount=transform(*buffer_,"trunk",msg->header.frame_id);
      Q q=(raw.normalized()*Q(mount.linear()).conjugate()).normalized();V3 w=mount.linear()*omega;
      imu_.add({t,q,w});auto& sample=pending_[key(msg->header.stamp)];sample.time=t;sample.orientation=q;sample.omega=w;
      pair(key(msg->header.stamp));
    }catch(const std::exception& error){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"IMU mount not ready: %s",error.what());}
  }
  void acceleration(geometry_msgs::msg::AccelWithCovarianceStamped::ConstSharedPtr msg){
    clockCheck();double t=seconds(msg->header.stamp);V3 a=vector(msg->accel.accel.linear);
    for(double c:msg->accel.covariance)if(!std::isfinite(c)){++rejected_;return;}
    if(msg->accel.covariance[0]<0||msg->accel.covariance[7]<0||msg->accel.covariance[14]<0){++rejected_;return;}
    double variance=std::max({msg->accel.covariance[0],msg->accel.covariance[7],msg->accel.covariance[14]});
    if(msg->header.frame_id!="trunk"||!fresh(now().seconds(),t,.3)||!a.allFinite()||!std::isfinite(variance)||variance<0){++rejected_;return;}
    auto& sample=pending_[key(msg->header.stamp)];sample.time=t;sample.acceleration=a;sample.variance=variance;
    acceleration_received_=t;pair(key(msg->header.stamp));
  }
  void height(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg){
    clockCheck();double t=seconds(msg->header.stamp),z=msg->pose.pose.position.z,variance=msg->pose.covariance[14];
    if(msg->header.frame_id!="odom"||!fresh(now().seconds(),t,.2)||!std::isfinite(z)||std::abs(z)>1.||
       !std::isfinite(variance)||variance<=0||variance>.04){++rejected_;return;}
    DorabEvent e;e.kind=DorabEventKind::Height;e.time=t;e.height=z;e.height_variance=variance;insert(e);
  }
  void contact(int leg,gazebo_msgs::msg::ContactsState::ConstSharedPtr msg){
    double t=seconds(msg->header.stamp);if(!fresh(now().seconds(),t))return;
    std::vector<V3> forces;std::string prefix=std::string(legs[leg])+"_foot";
    auto model=[](const std::string& n){auto i=n.find("::");return i==std::string::npos?std::string():n.substr(0,i);};
    for(const auto& s:msg->states){
      if(s.collision1_name.find(prefix)==std::string::npos&&s.collision2_name.find(prefix)==std::string::npos)continue;
      auto a=model(s.collision1_name),b=model(s.collision2_name);if(!a.empty()&&a==b)continue;
      if(msg->header.frame_id=="world"&&!s.contact_normals.empty()){
        bool vertical=false;for(const auto& n:s.contact_normals)if(std::isfinite(n.z)&&std::abs(n.z)>.5)vertical=true;
        if(!vertical)continue;
      }
      forces.push_back(vector(s.total_wrench.force));
    }
    double force=contactEvidence(forces);contacts_[leg].add({t,force>contact_config_.force_threshold,force});
  }
  void kinematics(){
    if(imu_.samples.empty()||joints_.samples.empty()||!timeline_->state().initialized())return;
    double t=std::min({now().seconds()-delay_,imu_.samples.back().time,joints_.samples.back().time});
    if(t<=last_kinematics_+1e-6)return;
    auto js=jointAt(joints_,t);auto im=imuAt(imu_,t);if(!js||!im)return;
    DorabEvent e;e.kind=DorabEventKind::Kinematics;e.time=t;e.orientation=im->orientation;
    for(int i=0;i<4;++i){
      e.feet[i].position=foot(geometry_,i,js->q.segment<3>(3*i)).position;
      auto interval=contactInterval(contacts_[i],t,contact_config_.preferred_window,contact_config_.minimum_window,
        contact_config_.contact_timeout,contact_config_.contact_gap_grace,contact_config_.force_threshold,contact_config_.force_scale);
      e.feet[i].confidence=interval?std::clamp(interval->confidence,0.,1.):0.;
    }
    insert(e);last_kinematics_=t;
  }
  void lidar(geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr msg){
    double t=seconds(msg->header.stamp);const auto& c=msg->twist.covariance;V3 v=vector(msg->twist.twist.linear);
    if(msg->header.frame_id!="trunk"||!fresh(now().seconds(),t,config_.history)||!v.allFinite()||v.head<2>().norm()>2){++rejected_;return;}
    DorabEvent e;e.kind=DorabEventKind::Lidar;e.time=t;e.velocity=v.head<2>();
    e.velocity_covariance<<c[0],c[1],c[6],c[7];insert(e);
  }
  void publish(){
    clockCheck();kinematics();double t=now().seconds();const auto& state=timeline_->state();
    if(!state.initialized()||t<=last_output_+1e-6)return;
    auto predicted=timeline_->predicted(t);if(!predicted.initialized())return;
    auto value=predicted.output();nav_msgs::msg::Odometry msg;
    msg.header.stamp=rclcpp::Time(int64_t(std::llround(value.time*1e9)),RCL_ROS_TIME);msg.header.frame_id="odom";msg.child_frame_id="trunk";
    msg.pose.pose.position.x=value.position.x();msg.pose.pose.position.y=value.position.y();msg.pose.pose.position.z=value.position.z();
    msg.pose.pose.orientation=message(value.orientation);
    msg.twist.twist.linear.x=value.velocity_body.x();msg.twist.twist.linear.y=value.velocity_body.y();msg.twist.twist.linear.z=value.velocity_body.z();
    msg.twist.twist.angular.x=value.omega_body.x();msg.twist.twist.angular.y=value.omega_body.y();msg.twist.twist.angular.z=value.omega_body.z();
    for(int i=0;i<6;++i)for(int j=0;j<6;++j){msg.pose.covariance[6*i+j]=value.pose_covariance(i,j);msg.twist.covariance[6*i+j]=value.twist_covariance(i,j);}
    output_->publish(msg);last_output_=t;
  }
 public:
  InvariantNode():Node("go1_t4_ekf"){
    if(declare_parameter("algorithm",std::string("contact_aided_riekf"))!="contact_aided_riekf")throw std::runtime_error("wrong InEKF algorithm configuration");
    for(auto p:std::vector<std::pair<std::string,double*>>{
      {"gyro_noise",&config_.gyro_noise},{"accel_noise",&config_.accel_noise},{"gyro_bias_noise",&config_.gyro_bias_noise},
      {"accel_bias_noise",&config_.accel_bias_noise},{"contact_noise",&config_.contact_noise},{"orientation_sigma",&config_.orientation_sigma},
      {"foot_sigma",&config_.foot_sigma},{"maximum_support_tilt_rad",&config_.max_tilt},{"minimum_support_height_m",&config_.min_height},
      {"maximum_support_height_m",&config_.max_height},{"history_length",&config_.history},{"max_imu_extrapolation_s",&config_.max_imu_extrapolation},
      {"lidar_gate_sigma",&config_.lidar_gate},{"contact_gate_sigma",&config_.contact_gate},{"slip_speed_mps",&config_.slip_speed},
      {"slip_hold_s",&config_.slip_hold},{"flat_ground_sigma_m",&config_.flat_ground_sigma},{"unknown_accel_noise",&config_.unknown_accel_noise},
      {"support_height_sigma_m",&config_.support_height_sigma},{"height_gate_sigma",&config_.height_gate}})
      *p.second=declare_parameter(p.first,*p.second);
    config_.flat_ground=declare_parameter("use_flat_ground",true);
    config_.use_support_height=declare_parameter("use_support_height",true);config_.validate();
    delay_=declare_parameter("processing_delay_s",.02);double rate=declare_parameter("frequency",50.);
    if(!std::isfinite(rate)||rate<20||rate>200||!std::isfinite(delay_)||delay_<0||delay_>.1)throw std::runtime_error("invalid InEKF rate/delay");
    timeline_=std::make_unique<DorabTimeline>(config_);
    buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());listener_=std::make_unique<tf2_ros::TransformListener>(*buffer_);
    output_=create_publisher<nav_msgs::msg::Odometry>("/t4/filtered",10);
    diagnostic_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",10);
    imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/t4/imu",100,std::bind(&InvariantNode::imu,this,std::placeholders::_1));
    acceleration_sub_=create_subscription<geometry_msgs::msg::AccelWithCovarianceStamped>("/t4/imu_accel",100,std::bind(&InvariantNode::acceleration,this,std::placeholders::_1));
    if(config_.use_support_height&&config_.flat_ground)
      height_sub_=create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/t4/body_height",50,
          std::bind(&InvariantNode::height,this,std::placeholders::_1));
    joint_sub_=create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::JointState::ConstSharedPtr m){
      double t=seconds(m->header.stamp);if(!fresh(now().seconds(),t))return;auto sample=jointSample(t,m->name,m->position,m->velocity);if(sample)joints_.add(*sample);
    });
    for(int i=0;i<4;++i)contact_subs_[i]=create_subscription<gazebo_msgs::msg::ContactsState>(std::string("/go1_contacts/")+legs[i],rclcpp::SensorDataQoS(),
      [this,i](gazebo_msgs::msg::ContactsState::ConstSharedPtr m){contact(i,m);});
    lidar_sub_=create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>("/t4/lidar_twist",20,std::bind(&InvariantNode::lidar,this,std::placeholders::_1));
    auto period=std::chrono::nanoseconds(int64_t(1e9/rate));
    timer_=rclcpp::create_timer(get_node_base_interface(),get_node_timers_interface(),get_clock(),rclcpp::Duration(period),std::bind(&InvariantNode::publish,this));
    diagnostic_timer_=rclcpp::create_timer(get_node_base_interface(),get_node_timers_interface(),get_clock(),rclcpp::Duration(std::chrono::seconds(1)),[this]{
      const auto& s=timeline_->state();double t=now().seconds();
      int level=!fresh(t,last_output_,.15)?2:((s.supports()==0&&s.lidarAge()>.2)||s.imuAge()>.1||s.verticalSource()=="inertial_only"?1:0);
      V3 bg=s.gyroBias(),ba=s.accelBias();
      std::ostringstream text;text<<"algorithm=contact_aided_riekf version="<<GO1_ODOMETRY_VERSION<<" supports="<<s.supports()
        <<" flat_ground_observed="<<s.groundObserved()<<" accel="<<fresh(t,acceleration_received_)
        <<" bg="<<bg.transpose()<<" ba="<<ba.transpose()<<" replay="<<timeline_->delayed<<" too_old="<<timeline_->too_old
        <<" rejected="<<rejected_<<" unpaired="<<unpaired_<<" contact_rejected="<<s.rejected_contacts<<" lidar_rejected="<<s.rejected_lidar
        <<" lidar_recoveries="<<s.lidar_recoveries
        <<" vertical_source="<<s.verticalSource()<<" height_age="<<s.heightAge()<<" height_updates="<<s.height_updates
        <<" height_rejected="<<s.height_rejected<<" height_recoveries="<<s.height_recoveries
        <<" height_redundant="<<s.height_redundant<<" vz_odom="<<s.verticalVelocity()
        <<" acceleration_world_z="<<s.worldAcceleration().z();
      diag(diagnostic_,now(),"go1_t4/inekf",level,text.str());
    });
    RCLCPP_INFO(get_logger(),"T4 _dorab: contact-aided right-invariant EKF; output /t4/filtered; no command publisher");
  }
};
} // namespace go1_odom
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<go1_odom::InvariantNode>());}
  catch(const std::exception& e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
