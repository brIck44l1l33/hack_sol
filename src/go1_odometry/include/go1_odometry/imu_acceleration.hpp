// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "go1_odometry/core.hpp"
#include <Eigen/Eigenvalues>
#include <array>

namespace go1_odom {
struct AccelerationConfig {
  bool includes_gravity=true;
  double gravity=9.80665, sigma=.1, orientation_sigma=.025, gyro_sigma=.02;
  double filter_tau=.05, min_dt=.0001, max_dt=.1;
  V3 bias_imu=V3::Zero();
  void validate() const {
    if(!std::isfinite(gravity)||gravity<=0||!std::isfinite(sigma)||sigma<=0||
       !std::isfinite(orientation_sigma)||orientation_sigma<0||
       !std::isfinite(gyro_sigma)||gyro_sigma<0||!std::isfinite(filter_tau)||filter_tau<0||
       !std::isfinite(min_dt)||min_dt<=0||!std::isfinite(max_dt)||max_dt<=min_dt||!bias_imu.allFinite())
      throw std::runtime_error("invalid IMU acceleration configuration");
  }
};
struct AccelerationEstimate {
  double time=0,dt=0,variance=0,filtered_variance=0;
  V3 body=V3::Zero(),world=V3::Zero(),filtered_world=V3::Zero();
};

// IMU preprocessing only: integration and bias estimation are downstream in
// InEKF; this helper performs no state update or stationary inference.
class ImuAcceleration {
  AccelerationConfig config_;
  double previous_time_=-1;
  V3 previous_omega_=V3::Zero(),filtered_=V3::Zero();
  bool have_filter_=false;
  double filtered_sigma_=0;
 public:
  std::string status="waiting for acceleration";
  explicit ImuAcceleration(const AccelerationConfig& c={}):config_(c){config_.validate();}
  void setGravity(double value){
    if(!std::isfinite(value)||value<9.5||value>10.1)throw std::runtime_error("invalid calibrated gravity");
    config_.gravity=value;
  }
  double gravity() const{return config_.gravity;}
  void reset(){previous_time_=-1;have_filter_=false;status="waiting for acceleration";}
  std::optional<AccelerationEstimate> update(double t,const V3& raw,const V3& omega_imu,
      const Q& world_from_imu,const Eigen::Isometry3d& body_from_imu,
      const std::array<double,9>& covariance) {
    auto invalid=[&](const char* reason)->std::optional<AccelerationEstimate>{reset();status=reason;return {};};
    if(!std::isfinite(t)||!raw.allFinite()||!omega_imu.allFinite()||!validQuaternion(world_from_imu)||
       !body_from_imu.matrix().allFinite())return invalid("invalid acceleration, orientation or transform");
    if(covariance[0]==-1)return invalid("input acceleration marked unavailable");
    Eigen::Matrix3d C;
    for(int i=0;i<9;++i){
      if(!std::isfinite(covariance[i]))return invalid("nonfinite acceleration covariance");
      C(i/3,i%3)=covariance[i];
    }
    if(!C.isApprox(C.transpose(),1e-8))return invalid("asymmetric acceleration covariance");
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(C);
    if(solver.info()!=Eigen::Success||solver.eigenvalues().minCoeff()<-1e-10)
      return invalid("non-positive-semidefinite acceleration covariance");
    double input_variance=std::max(config_.sigma*config_.sigma,solver.eigenvalues().maxCoeff());
    if(previous_time_>=0&&t<=previous_time_){status="non-increasing acceleration timestamp";return {};}
    const auto R_BI=body_from_imu.linear();
    const Eigen::Matrix3d R_OI=world_from_imu.normalized().toRotationMatrix();
    const Eigen::Matrix3d R_OB=R_OI*R_BI.transpose();
    const V3 r=body_from_imu.translation(),omega=R_BI*omega_imu;
    double dt=t-previous_time_;
    if(previous_time_<0||dt>config_.max_dt){
      previous_time_=t;previous_omega_=omega;have_filter_=false;
      status="warming up angular acceleration";return {};
    }
    if(dt<config_.min_dt){status="acceleration interval too short";return {};}
    const V3 alpha=(omega-previous_omega_)/dt;
    V3 at_imu=R_BI*(raw-config_.bias_imu);
    if(config_.includes_gravity)at_imu-=R_OB.transpose()*V3(0,0,config_.gravity);
    AccelerationEstimate result;result.time=t;result.dt=dt;
    result.body=at_imu-alpha.cross(r)-omega.cross(omega.cross(r));
    result.world=R_OB*result.body;
    // An isotropic conservative approximation, NOT a calibrated full covariance.
    // Include lever-arm gyro/derivative uncertainty and orientation uncertainty;
    // do not decrease it because a low-pass filter makes the plot look smoother.
    double orientation_term=std::pow((raw-config_.bias_imu).norm()*config_.orientation_sigma,2);
    double rotation_term=r.squaredNorm()*config_.gyro_sigma*config_.gyro_sigma*(2/(dt*dt)+4*omega.squaredNorm());
    result.variance=input_variance+3*orientation_term+6*rotation_term;
    if(!result.body.allFinite()||!result.world.allFinite()||!std::isfinite(result.variance))
      return invalid("nonfinite corrected acceleration");
    double weight=config_.filter_tau==0?1.:-std::expm1(-dt/config_.filter_tau);
    if(!have_filter_){filtered_=result.world;filtered_sigma_=std::sqrt(result.variance);have_filter_=true;}
    else {
      filtered_+=weight*(result.world-filtered_);
      // Retain uncertainty from previous samples, allowing correlated errors.
      filtered_sigma_=(1-weight)*filtered_sigma_+weight*std::sqrt(result.variance);
    }
    result.filtered_variance=filtered_sigma_*filtered_sigma_;
    result.filtered_world=filtered_;
    previous_time_=t;previous_omega_=omega;status="processed; gravity-free trunk acceleration";
    return result;
  }
};
} // namespace go1_odom
