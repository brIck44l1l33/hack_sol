// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "go1_odometry/core.hpp"
#include "InEKF.h"
#include <memory>

namespace go1_odom {
struct DorabConfig {
  double gyro_noise=.02,accel_noise=.2,gyro_bias_noise=.0001,accel_bias_noise=.001;
  double contact_noise=.02,orientation_sigma=.02,foot_sigma=.008;
  double max_tilt=.9,min_height=.08,max_height=.7,history=1.,max_imu_extrapolation=.05;
  double lidar_gate=5.,contact_gate=5.,slip_speed=.2,slip_hold=.15;
  double flat_ground_sigma=.02,unknown_accel_noise=1.,support_height_sigma=.05,height_gate=5.;
  bool flat_ground=true,use_support_height=true;
  void validate() const;
};
struct SupportObservation {V3 position=V3::Zero();double confidence=0;};
enum class DorabEventKind {Imu=0,Kinematics=1,Lidar=2,Height=3};
struct DorabEvent {
  double time=0;DorabEventKind kind=DorabEventKind::Imu;
  Q orientation=Q::Identity();V3 omega=V3::Zero(),acceleration=V3::Zero();double acceleration_variance=.01;
  double height=0.,height_variance=.0025;
  std::array<SupportObservation,4> feet;
  Eigen::Vector2d velocity=Eigen::Vector2d::Zero();Eigen::Matrix2d velocity_covariance=.0016*Eigen::Matrix2d::Identity();
};
struct DorabOutput {
  double time=0;Q orientation=Q::Identity();V3 position=V3::Zero(),velocity_body=V3::Zero(),omega_body=V3::Zero();
  Eigen::Matrix<double,6,6> pose_covariance=Eigen::Matrix<double,6,6>::Identity();
  Eigen::Matrix<double,6,6> twist_covariance=Eigen::Matrix<double,6,6>::Identity();
};

// Actual right-invariant SE_K(3) EKF. The upstream library performs propagation,
// contact-state augmentation/removal and Lie-group/Joseph corrections.
class DorabCore {
  DorabConfig cfg_;
  std::unique_ptr<inekf::InEKF> filter_;
  double time_=-1,last_imu_=-1,last_lidar_=-1,last_lidar_seen_=-1,ground_center_z_=0,last_feet_time_=-1;
  double last_height_=-1,last_height_correction_=-1,height_offset_=0,previous_height_=0;
  bool height_reference_=false;int height_consistency_=0;
  bool initialized_=false,have_ground_=false,have_feet_=false;
  V3 omega_=V3::Zero(),specific_force_=V3(0,0,9.81),linear_acceleration_=V3::Zero();
  Q measured_orientation_=Q::Identity(),previous_feet_orientation_=Q::Identity();
  std::array<SupportObservation,4> previous_feet_;
  std::array<double,4> slip_until_{};
  V3 lidar_world_=V3::Zero(),previous_lidar_world_=V3::Zero();
  int lidar_consistency_=0;
  bool correct(const Eigen::VectorXd& residual,const Eigen::MatrixXd& H,const Eigen::MatrixXd& N,double gate);
  void removeContacts();
  void orientationCorrection(const Q& orientation);
  void kinematics(const DorabEvent& e);
  void lidar(const DorabEvent& e);
  void floorCorrection();
  void supportHeight(const DorabEvent& event);
  void finiteState() const;
 public:
  uint64_t rejected_contacts=0,rejected_lidar=0,lidar_recoveries=0;
  uint64_t height_updates=0,height_rejected=0,height_recoveries=0,height_redundant=0;
  explicit DorabCore(const DorabConfig& cfg={});
  DorabCore(const DorabCore& other);
  DorabCore& operator=(const DorabCore& other);
  void apply(const DorabEvent& event);
  void advance(double target);
  DorabOutput output() const;
  bool initialized() const{return initialized_;}
  double time() const{return time_;}
  double imuAge() const{return initialized_?time_-last_imu_:1e9;}
  double lidarAge() const{return initialized_&&last_lidar_>=0?time_-last_lidar_:1e9;}
  int supports() const;
  bool groundObserved() const{return have_ground_&&supports()>0;}
  V3 gyroBias() const;
  V3 accelBias() const;
  double heightAge() const{return last_height_>=0?time_-last_height_:1e9;}
  double heightCorrectionAge() const{return last_height_correction_>=0?time_-last_height_correction_:1e9;}
  std::string verticalSource() const;
  V3 worldAcceleration() const;
  double verticalVelocity() const;

};

// Bounded exact replay of recorded events. Delayed lidar corrects at its own
// simulation timestamp; newer IMU/contact events are replayed deterministically.
class DorabTimeline {
  DorabConfig cfg_;DorabCore base_,current_;
  std::vector<DorabEvent> events_;
  std::vector<std::shared_ptr<const DorabCore>> snapshots_;
 public:
  uint64_t delayed=0,too_old=0,duplicates=0;
  explicit DorabTimeline(const DorabConfig& cfg={}):cfg_(cfg),base_(cfg),current_(cfg){}
  bool insert(const DorabEvent& event);
  const DorabCore& state() const{return current_;}
  DorabCore predicted(double target) const;
  size_t historySize() const{return events_.size();}
};
} // namespace go1_odom
