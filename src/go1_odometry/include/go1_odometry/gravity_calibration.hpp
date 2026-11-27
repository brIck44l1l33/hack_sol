// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "go1_odometry/core.hpp"

namespace go1_odom {
// Caller must establish rest independently using contacts, 3-D leg velocity,
// fresh lidar velocity and gyro. IMU magnitude alone cannot distinguish rest
// from acceleration/freefall. Never calibrate on moving or unsupported samples.
class StationaryGravity {
  double start_=-1,last_=-1,mean_=0,m2_=0;unsigned count_=0;
 public:
  bool locked=false;
  std::string status="waiting for verified stationary support";
  void clear(){start_=last_=-1;mean_=m2_=0;count_=0;}
  std::optional<double> update(double t,const V3& raw,const Q& world_from_imu,
      const V3& bias_imu,bool verified_stationary){
    if(locked)return {};
    if(!verified_stationary){clear();status="waiting for verified stationary support";return {};}
    if(!std::isfinite(t)||!raw.allFinite()||!bias_imu.allFinite()||!validQuaternion(world_from_imu)){
      clear();status="invalid gravity sample";return {};
    }
    V3 world=world_from_imu.normalized()*(raw-bias_imu);
    if(world.z()<9.5||world.z()>10.1||world.head<2>().norm()>.15){
      clear();status="stationary IMU convention/orientation mismatch: expected upward specific force";return {};
    }
    if(last_>=0&&t<=last_){status="non-increasing gravity timestamp";return {};}
    if(last_>=0&&t-last_>.05)clear();
    if(start_<0)start_=t;last_=t;++count_;
    double delta=world.z()-mean_;mean_+=delta/count_;m2_+=delta*(world.z()-mean_);
    status="collecting verified stationary specific force";
    if(count_<64||t-start_<.5)return {};
    if(m2_/(count_-1)>.04){clear();status="stationary acceleration too noisy for gravity calibration";return {};}
    locked=true;status="gravity calibrated from verified stationary specific force";return mean_;
  }
};
} // namespace go1_odom
