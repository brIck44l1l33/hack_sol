// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/ros_helpers.hpp"
#include "go1_odometry/contact_kinematics.hpp"
#include "go1_odometry/imu_acceleration.hpp"
#include "go1_odometry/gravity_calibration.hpp"
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <gazebo_msgs/msg/contacts_state.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <urdf/model.h>
#include <fstream>
#include <sstream>
#include <functional>
#include <chrono>
#include <cstdint>

namespace go1_odom {
class SensorNode:public rclcpp::Node {
 Geometry geometry_;History<ImuSample> imu_;History<JointSample> joints_;std::array<History<ContactSample>,4> contacts_;
 std::optional<double> heading_,height_origin_;double previous_clock_=-1;
 std::unique_ptr<tf2_ros::Buffer> buffer_;std::unique_ptr<tf2_ros::TransformListener> listener_;
 rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
 rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr leg_pub_;
 rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr height_pub_;
 rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_;
 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
 rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
 std::array<rclcpp::Subscription<gazebo_msgs::msg::ContactsState>::SharedPtr,4> contact_subs_;
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
 rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr lidar_sub_;
 rclcpp::TimerBase::SharedPtr diagnostic_timer_,kinematic_timer_;
 ContactKinematicsConfig kinematic_config_;
 ImuAcceleration acceleration_;
 StationaryGravity gravity_calibration_;V3 acceleration_bias_=V3::Zero();
 bool calibrate_gravity_=true,verified_stationary_=false;
 rclcpp::Publisher<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr accel_pub_,accel_filtered_pub_;
 double last_acceleration_=-1,acceleration_norm_=0,filtered_acceleration_norm_=0;
 double raw_acceleration_norm_=0,corrected_acceleration_world_z_=0;
 uint64_t acceleration_processed_=0,acceleration_skipped_=0;
 bool acceleration_valid_=false;
 double last_imu_=-1,last_legs_=-1,last_height_=-1,lidar_time_=-1,lidar_speed_=100,still_since_=-1;
 double previous_joint_time_=-1,previous_processing_time_=-1;
 uint64_t attempts_=0,measurements_=0,no_contact_=0,missing_joints_=0,missing_imu_=0,invalid_motion_=0,waiting_time_=0;
 bool measurement_valid_=false;
 bool model_ok_=true;std::string status_="waiting for IMU, joints and contacts";
 bool clockReset(){double t=now().seconds();bool reset=previous_clock_>=0&&t<previous_clock_-.01;previous_clock_=t;
  if(reset){imu_.clear();joints_.clear();for(auto& c:contacts_)c.clear();heading_.reset();height_origin_.reset();
   last_imu_=last_legs_=last_height_=lidar_time_=still_since_=previous_joint_time_=previous_processing_time_=-1;
   throw std::runtime_error("simulation clock moved backwards: restart a fresh T4 pair");}return reset;}
 void checkModel(const std::string& xml) {
  urdf::Model m;if(!m.initString(xml))throw std::runtime_error("invalid Go1 URDF");
  auto check=[&](const std::string& n,const V3& pos,const V3& axis){auto j=m.getJoint(n);if(!j)throw std::runtime_error("missing "+n);
   auto& p=j->parent_to_joint_origin_transform.position;V3 actual(p.x,p.y,p.z);
   auto& r=j->parent_to_joint_origin_transform.rotation;
   if((actual-pos).norm()>1e-5||std::abs(r.x)+std::abs(r.y)+std::abs(r.z)>1e-6||
      (j->type!=urdf::Joint::FIXED&&(V3(j->axis.x,j->axis.y,j->axis.z)-axis).norm()>1e-6))
      throw std::runtime_error("unsupported geometry: "+n);};
  for(int l=0;l<4;++l){std::string n=legs[l];check(n+"_hip_joint",geometry_.hips[l],V3::UnitX());
   check(n+"_thigh_joint",V3(0,geometry_.lateral[l],0),V3::UnitY());
   check(n+"_calf_joint",V3(0,0,-geometry_.thigh),V3::UnitY());
   check(n+"_foot_fixed",V3(0,0,-geometry_.calf),V3::Zero());}
 }
 void imuCallback(sensor_msgs::msg::Imu::ConstSharedPtr msg){
  clockReset();double t=seconds(msg->header.stamp);
  Q raw=quaternion(msg->orientation);V3 w=vector(msg->angular_velocity);
  if(!fresh(now().seconds(),t)||!validQuaternion(raw)||!w.allFinite()||msg->orientation_covariance[0]<0)return;
  try{
   auto T=transform(*buffer_,"trunk",msg->header.frame_id);
   Q body=(raw.normalized()*Q(T.linear()).conjugate()).normalized();
   if(!heading_)heading_=yaw(body);
   Q alignment(Eigen::AngleAxisd(-*heading_,V3::UnitZ()));
   ImuSample v{t,(alignment*body).normalized(),T.linear()*w};
   if(!imu_.add(v))return;
   auto out=*msg;out.orientation=message(alignment*raw.normalized());
   double sigma_rp=get_parameter("imu_orientation_sigma").as_double(),sigma_y=get_parameter("imu_yaw_sigma").as_double();
   out.orientation_covariance.fill(0);out.angular_velocity_covariance.fill(0);
   for(int i=0;i<3;++i){double s=i==2?sigma_y:sigma_rp;out.orientation_covariance[i*3+i]=s*s;
    out.angular_velocity_covariance[i*3+i]=std::pow(get_parameter("imu_gyro_sigma").as_double(),2);}
   // This IMU topic supplies attitude/gyro; InEKF reads acceleration separately.
   out.linear_acceleration_covariance.fill(0);out.linear_acceleration_covariance[0]=-1;
   imu_pub_->publish(out);last_imu_=t;
   processAcceleration(*msg,alignment*raw.normalized(),T);
  }catch(const std::exception& e){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"IMU transform unavailable: %s",e.what());}
 }
 void processAcceleration(const sensor_msgs::msg::Imu& msg,const Q& world_from_imu,
                          const Eigen::Isometry3d& body_from_imu){
  double t=seconds(msg.header.stamp);
  raw_acceleration_norm_=vector(msg.linear_acceleration).norm();
  auto estimate=acceleration_.update(t,vector(msg.linear_acceleration),vector(msg.angular_velocity),
                                   world_from_imu,body_from_imu,msg.linear_acceleration_covariance);
  if(!estimate){acceleration_valid_=false;++acceleration_skipped_;
   if(!gravity_calibration_.locked)gravity_calibration_.clear();return;}
  if(calibrate_gravity_){
   auto g=gravity_calibration_.update(t,vector(msg.linear_acceleration),world_from_imu,acceleration_bias_,
       verified_stationary_&&fresh(t,last_legs_,.1)&&vector(msg.angular_velocity).norm()<.02&&
       msg.linear_acceleration_covariance[0]>=0);
   if(g){acceleration_.setGravity(*g);RCLCPP_INFO(get_logger(),"T4 stationary calibrated gravity %.8f m/s2",*g);}
  }

  geometry_msgs::msg::AccelWithCovarianceStamped body,filtered;
  body.header=msg.header;body.header.frame_id="trunk";
  filtered.header=msg.header;filtered.header.frame_id="odom";
  for(int axis=0;axis<3;++axis){
   body.accel.covariance[axis*6+axis]=estimate->variance;
   filtered.accel.covariance[axis*6+axis]=estimate->filtered_variance;
   body.accel.covariance[(axis+3)*6+axis+3]=1e6;
   filtered.accel.covariance[(axis+3)*6+axis+3]=1e6;
  }
  body.accel.accel.linear.x=estimate->body.x();body.accel.accel.linear.y=estimate->body.y();
  body.accel.accel.linear.z=estimate->body.z();
  filtered.accel.accel.linear.x=estimate->filtered_world.x();
  filtered.accel.accel.linear.y=estimate->filtered_world.y();
  filtered.accel.accel.linear.z=estimate->filtered_world.z();
  accel_pub_->publish(body);accel_filtered_pub_->publish(filtered);
  last_acceleration_=t;acceleration_valid_=true;acceleration_norm_=estimate->body.norm();
  filtered_acceleration_norm_=estimate->filtered_world.norm();corrected_acceleration_world_z_=estimate->world.z();++acceleration_processed_;
 }
 void contactCallback(int leg,gazebo_msgs::msg::ContactsState::ConstSharedPtr m){
  clockReset();double t=seconds(m->header.stamp);if(!fresh(now().seconds(),t))return;
  std::vector<V3> forces;
  std::string prefix=std::string(legs[leg])+"_foot";
  for(auto& s:m->states){
   // Only physical contact records involving this foot; never read world positions.
   if(s.collision1_name.find(prefix)==std::string::npos&&s.collision2_name.find(prefix)==std::string::npos)continue;
   auto model=[](const std::string& name){auto i=name.find("::");return i==std::string::npos?std::string():name.substr(0,i);};
   auto first=model(s.collision1_name),second=model(s.collision2_name);
   if(!first.empty()&&first==second)continue; // self-contact is not ground support
   if(m->header.frame_id=="world"&&!s.contact_normals.empty()){
    bool upward=false;for(auto& n:s.contact_normals)if(std::isfinite(n.z)&&std::abs(n.z)>.5)upward=true;
    if(!upward)continue; // ignore a foot hitting a vertical wall
   }
   forces.push_back(vector(s.total_wrench.force));
  }
  double evidence=contactEvidence(forces);
  contacts_[leg].add({t,evidence>kinematic_config_.force_threshold,evidence});
 }
 void jointCallback(sensor_msgs::msg::JointState::ConstSharedPtr m){
  clockReset();double t=seconds(m->header.stamp);
  if(!model_ok_||!fresh(now().seconds(),t)||t<=previous_joint_time_)return;
  auto js=jointSample(t,m->name,m->position,m->velocity); // effort intentionally ignored.
  if(!js){status_="invalid or incomplete joint positions/velocities";return;}
  if(!joints_.add(*js))return;
  previous_joint_time_=t;
 }
 void processKinematics(){
  clockReset();++attempts_;measurement_valid_=false;
  if(!model_ok_){status_="unsupported robot kinematic model";return;}
  double target=now().seconds()-get_parameter("processing_delay_s").as_double();
  if(joints_.samples.empty()){++missing_joints_;status_="waiting for joint positions";return;}
  if(imu_.samples.empty()){++missing_imu_;status_="waiting for IMU";return;}
  target=std::min({target,joints_.samples.back().time,imu_.samples.back().time});
  if(!fresh(now().seconds(),target,.1)||target<=previous_processing_time_+1e-6){
   ++waiting_time_;status_="waiting for new common sensor time";return;
  }
  previous_processing_time_=target;
  auto support_orientation=imuAt(imu_,target,kinematic_config_.imu_max_gap);
  if(support_orientation&&support_orientation->orientation.toRotationMatrix()(2,2)<
      std::cos(get_parameter("maximum_support_tilt_rad").as_double())){
   measurement_valid_=false;still_since_=-1;status_="support geometry invalid: excessive body tilt";return;
  }
  // Publish height independently, including a short new stance for which no
  // reliable velocity difference can yet be computed.
  auto height=estimateSupportHeight(geometry_,joints_,imu_,contacts_,target,kinematic_config_);
  if(height){
   if(!height_origin_)height_origin_=height->height;
   geometry_msgs::msg::PoseWithCovarianceStamped h;
   h.header.stamp=rclcpp::Time(int64_t(std::llround(height->time*1e9)),RCL_ROS_TIME);
   h.header.frame_id="odom";h.pose.pose.position.z=height->height-*height_origin_;
   h.pose.pose.orientation.w=1.;
   for(int i=0;i<6;++i)h.pose.covariance[6*i+i]=i==2?height->variance:1e3;
   height_pub_->publish(h);last_height_=height->time;
  }
  auto result=estimateContactKinematics(geometry_,joints_,imu_,contacts_,target,kinematic_config_);
  if(!result.estimate){
   status_=kinematicStatus(result.status);
   if(result.status==KinematicStatus::MissingJoints)++missing_joints_;
   else if(result.status==KinematicStatus::MissingImu)++missing_imu_;
   else if(result.status==KinematicStatus::NoContactWindow)++no_contact_;
   else if(result.status==KinematicStatus::InvalidJointMotion)++invalid_motion_;
   return;
  }
  const auto& est=*result.estimate;double t=est.time;
  if(t<=last_legs_+1e-6){++waiting_time_;status_="waiting for a new kinematic interval";return;}
  bool stationary= fresh(t,lidar_time_,.2)&&lidar_speed_<.008&&est.omega.norm()<.02&&est.velocity.norm()<.035&&est.supports>=2;
  if(!stationary)still_since_=-1;else if(still_since_<0)still_since_=t;
  bool zero_xy=still_since_>=0&&t-still_since_>.5;verified_stationary_=zero_xy;
  geometry_msgs::msg::TwistWithCovarianceStamped twist;
  twist.header.stamp=rclcpp::Time(int64_t(std::llround(t*1e9)),RCL_ROS_TIME);twist.header.frame_id="trunk";
  twist.twist.twist.linear.x=zero_xy?0.:est.velocity.x();twist.twist.twist.linear.y=zero_xy?0.:est.velocity.y();
  twist.twist.twist.linear.z=est.velocity.z();
  for(int i=0;i<6;++i)twist.twist.covariance[6*i+i]=i<3?est.variance[i]:1e3;
  if(zero_xy){twist.twist.covariance[0]=twist.twist.covariance[7]=.0004;}
  leg_pub_->publish(twist);
  last_legs_=t;++measurements_;measurement_valid_=true;
  status_="measured supports="+std::to_string(est.supports)+" residual="+std::to_string(est.residual)+
   " interval_s="+std::to_string(est.window)+" confidence="+std::to_string(est.mean_confidence)+
   " weights="+std::to_string(est.weights[0])+","+std::to_string(est.weights[1])+","+
   std::to_string(est.weights[2])+","+std::to_string(est.weights[3])+
   " coverage="+std::to_string(est.coverage[0])+","+std::to_string(est.coverage[1])+","+
   std::to_string(est.coverage[2])+","+std::to_string(est.coverage[3])+" velocity_source=contact_position_interval"+
   (zero_xy?" stationary XY":"");
 }
 public:
 SensorNode():Node("go1_sensor_odometry") {
  declare_parameter("contact_timeout_s",.04);
  declare_parameter("maximum_support_tilt_rad",.9);
  declare_parameter("leg_outlier_mps",.15);declare_parameter("imu_orientation_sigma",.015);
  declare_parameter("joint_difference_window_s",.03);declare_parameter("leg_output_rate_hz",50.);
  declare_parameter("minimum_contact_window_s",.005);declare_parameter("contact_gap_grace_s",.002);
  declare_parameter("processing_delay_s",.01);
  declare_parameter("contact_force_threshold_n",.3);declare_parameter("contact_force_scale_n",5.);
  if(!std::isfinite(get_parameter("maximum_support_tilt_rad").as_double())||
     get_parameter("maximum_support_tilt_rad").as_double()<=0||get_parameter("maximum_support_tilt_rad").as_double()>=1.5707963267948966||
     get_parameter("joint_difference_window_s").as_double()<.005||get_parameter("joint_difference_window_s").as_double()>.08||
     get_parameter("leg_output_rate_hz").as_double()<20||get_parameter("leg_output_rate_hz").as_double()>200||
     get_parameter("minimum_contact_window_s").as_double()<.002||
     get_parameter("minimum_contact_window_s").as_double()>get_parameter("joint_difference_window_s").as_double()||
     get_parameter("processing_delay_s").as_double()<0||get_parameter("processing_delay_s").as_double()>.05||
     get_parameter("contact_timeout_s").as_double()<=0||get_parameter("contact_force_scale_n").as_double()<=0||
     get_parameter("leg_outlier_mps").as_double()<=0||get_parameter("contact_force_threshold_n").as_double()<0||
     get_parameter("contact_gap_grace_s").as_double()<0||
     get_parameter("contact_gap_grace_s").as_double()>=get_parameter("minimum_contact_window_s").as_double())
   throw std::runtime_error("invalid joint difference window or leg output rate");
  kinematic_config_.preferred_window=get_parameter("joint_difference_window_s").as_double();
  kinematic_config_.minimum_window=get_parameter("minimum_contact_window_s").as_double();
  kinematic_config_.contact_timeout=get_parameter("contact_timeout_s").as_double();
  kinematic_config_.contact_gap_grace=get_parameter("contact_gap_grace_s").as_double();
  kinematic_config_.force_threshold=get_parameter("contact_force_threshold_n").as_double();
  kinematic_config_.force_scale=get_parameter("contact_force_scale_n").as_double();
  kinematic_config_.huber_mps=get_parameter("leg_outlier_mps").as_double();
  declare_parameter("imu_yaw_sigma",.025);declare_parameter("imu_gyro_sigma",.02);
  declare_parameter("acceleration_includes_gravity",true);
  declare_parameter("acceleration_calibrate_gravity_stationary",true);
  declare_parameter("acceleration_gravity_mps2",9.80665);
  declare_parameter("acceleration_sigma_mps2",.1);
  declare_parameter("acceleration_filter_tau_s",.05);
  declare_parameter("acceleration_max_gap_s",.1);
  declare_parameter("acceleration_bias_imu",std::vector<double>{0.,0.,0.});
  AccelerationConfig acceleration_config;
  acceleration_config.includes_gravity=get_parameter("acceleration_includes_gravity").as_bool();
  acceleration_config.gravity=get_parameter("acceleration_gravity_mps2").as_double();
  acceleration_config.sigma=get_parameter("acceleration_sigma_mps2").as_double();
  acceleration_config.filter_tau=get_parameter("acceleration_filter_tau_s").as_double();
  acceleration_config.max_dt=get_parameter("acceleration_max_gap_s").as_double();
  acceleration_config.orientation_sigma=std::max(get_parameter("imu_orientation_sigma").as_double(),
                                               get_parameter("imu_yaw_sigma").as_double());
  acceleration_config.gyro_sigma=get_parameter("imu_gyro_sigma").as_double();
  auto bias=get_parameter("acceleration_bias_imu").as_double_array();
  if(bias.size()!=3)throw std::runtime_error("acceleration_bias_imu must have 3 elements");
  acceleration_config.bias_imu=V3(bias[0],bias[1],bias[2]);
  acceleration_=ImuAcceleration(acceleration_config);acceleration_bias_=acceleration_config.bias_imu;
  calibrate_gravity_=get_parameter("acceleration_calibrate_gravity_stationary").as_bool()&&acceleration_config.includes_gravity;
  declare_parameter("model_path",std::string());
  std::ifstream f(get_parameter("model_path").as_string());std::stringstream text;text<<f.rdbuf();
  if(!f) {
   throw std::runtime_error("cannot open Go1 kinematic model");
  }
  checkModel(text.str());
  buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());listener_=std::make_unique<tf2_ros::TransformListener>(*buffer_);
  imu_pub_=create_publisher<sensor_msgs::msg::Imu>("/t4/imu",10);
  leg_pub_=create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("/t4/leg_twist",10);
  height_pub_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/t4/body_height",10);
  diag_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics",10);
  accel_pub_=create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>("/t4/imu_accel",10);
  accel_filtered_pub_=create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>("/t4/imu_accel_filtered",10);
  imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/imu/data",rclcpp::SensorDataQoS(),std::bind(&SensorNode::imuCallback,this,std::placeholders::_1));
  joints_sub_=create_subscription<sensor_msgs::msg::JointState>("/joint_states",rclcpp::SensorDataQoS(),std::bind(&SensorNode::jointCallback,this,std::placeholders::_1));
  for(int l=0;l<4;++l)contact_subs_[l]=create_subscription<gazebo_msgs::msg::ContactsState>(std::string("/go1_contacts/")+legs[l],rclcpp::SensorDataQoS(),[this,l](gazebo_msgs::msg::ContactsState::ConstSharedPtr m){contactCallback(l,m);});
  description_sub_=create_subscription<std_msgs::msg::String>("/robot_description",rclcpp::QoS(1).transient_local().reliable(),[this](std_msgs::msg::String::ConstSharedPtr m){try{checkModel(m->data);model_ok_=true;}catch(const std::exception& e){model_ok_=false;status_=e.what();RCLCPP_ERROR(get_logger(),"%s",e.what());}});
  lidar_sub_=create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>("/t4/lidar_twist",10,[this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m){lidar_time_=seconds(m->header.stamp);auto& v=m->twist.twist.linear;lidar_speed_=std::hypot(v.x,v.y);});
  auto period=std::chrono::nanoseconds(static_cast<int64_t>(std::llround(1e9/get_parameter("leg_output_rate_hz").as_double())));
  kinematic_timer_=rclcpp::create_timer(get_node_base_interface(),get_node_timers_interface(),get_clock(),
    rclcpp::Duration(period),std::bind(&SensorNode::processKinematics,this));
  diagnostic_timer_=rclcpp::create_timer(get_node_base_interface(),get_node_timers_interface(),get_clock(),rclcpp::Duration(std::chrono::seconds(1)),[this]{
   double t=now().seconds();bool ok=model_ok_&&fresh(t,last_imu_)&&fresh(t,last_legs_)&&measurement_valid_;
   std::string counts=" attempts="+std::to_string(attempts_)+" measured="+std::to_string(measurements_)+
     " no_contact="+std::to_string(no_contact_)+" missing_joints="+std::to_string(missing_joints_)+
     " missing_imu="+std::to_string(missing_imu_)+" invalid_motion="+std::to_string(invalid_motion_)+
     " waiting_time="+std::to_string(waiting_time_);
   diag(diag_,now(),"go1_t4/sensors",ok?0:1,std::string("version=")+GO1_ODOMETRY_VERSION+" "+status_+
     " height="+std::to_string(fresh(t,last_height_))+counts);
   bool rest_residual=verified_stationary_&&fresh(t,last_legs_,.1)&&acceleration_norm_>.5;
   diag(diag_,now(),"go1_t4/acceleration",rest_residual?2:(acceleration_valid_&&fresh(t,last_acceleration_)?0:1),
     acceleration_.status+" processed="+std::to_string(acceleration_processed_)+
     " skipped="+std::to_string(acceleration_skipped_)+
     " raw_norm_mps2="+std::to_string(raw_acceleration_norm_)+
     " includes_gravity="+std::to_string(get_parameter("acceleration_includes_gravity").as_bool())+
     " effective_gravity_mps2="+std::to_string(acceleration_.gravity())+
     " gravity_calibration="+gravity_calibration_.status+
     " stationary_residual_error="+std::to_string(rest_residual)+
     " configured_gravity_mps2="+std::to_string(get_parameter("acceleration_gravity_mps2").as_double())+
     " corrected_world_z_mps2="+std::to_string(corrected_acceleration_world_z_)+
     " body_norm_mps2="+std::to_string(acceleration_norm_)+
     " filtered_world_norm_mps2="+std::to_string(filtered_acceleration_norm_));});
 }
};
}
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<go1_odom::SensorNode>());}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
