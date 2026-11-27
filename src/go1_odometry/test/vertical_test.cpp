// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/inekf_core.hpp"
#include "go1_odometry/imu_acceleration.hpp"
#include "go1_odometry/gravity_calibration.hpp"
#include <Eigen/Eigenvalues>
#include <iostream>
#include <vector>
#include <algorithm>
#include <iomanip>
using namespace go1_odom;
int checks=0;
void require(bool ok,const char* label){++checks;if(!ok)throw std::runtime_error(label);}
DorabEvent imu(double t,double az=0.){DorabEvent e;e.time=t;e.acceleration.z()=az;return e;}
DorabEvent height(double t,double z=0.){DorabEvent e;e.time=t;e.kind=DorabEventKind::Height;e.height=z;return e;}
DorabEvent lidar(double t,double vx=0.){DorabEvent e;e.time=t;e.kind=DorabEventKind::Lidar;e.velocity.x()=vx;return e;}
DorabEvent feet(double t,double confidence=.8){
 DorabEvent e;e.time=t;e.kind=DorabEventKind::Kinematics;
 e.feet[0]={V3(.1881,-.12675,-.28),confidence};e.feet[1]={V3(.1881,.12675,-.28),confidence};
 e.feet[2]={V3(-.1881,-.12675,-.28),confidence};e.feet[3]={V3(-.1881,.12675,-.28),confidence};return e;
}
void covariance(const DorabOutput& out){
 for(const auto& p:{out.pose_covariance,out.twist_covariance}){
  require(p.allFinite()&&p.isApprox(p.transpose(),1e-8),"finite symmetric covariance");
  require(Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>>(p).eigenvalues().minCoeff()>-1e-8,"PSD covariance");
 }
}
int main(){try{
 // End-to-end gravity: actual preprocessor output drives the actual InEKF.
 // This covers both sides of the gravity removal/restoration interface.
 for(const Q& q:{Q::Identity(),Q(Eigen::AngleAxisd(.3,V3::UnitX())*Eigen::AngleAxisd(-.2,V3::UnitY())),
                  Q(Eigen::AngleAxisd(3.141592653589793,V3::UnitX()))}){
  ImuAcceleration preprocess;DorabCore filter;Eigen::Isometry3d mount=Eigen::Isometry3d::Identity();
  std::array<double,9> cov{};
  for(int i=0;i<=1000;++i){double t=1+i*.005;
   auto value=preprocess.update(t,q.conjugate()*V3(0,0,9.80665),V3::Zero(),q,mount,cov);
   if(!value)continue;
   require(value->body.norm()<1e-10,"stationary gravity compensated before filter");
   DorabEvent e;e.time=t;e.orientation=q;e.acceleration=value->body;filter.apply(e);
  }
  require(filter.output().position.norm()<1e-8,"no double gravity in preprocessor to InEKF chain");
 }
 // Magnitude calibration is gated by externally verified rest, not inferred from raw IMU alone.
 {
  StationaryGravity calibration;std::optional<double> estimate;
  for(int i=0;i<=200;++i)estimate=calibration.update(1+i*.005,V3(0,0,9.8),Q::Identity(),V3::Zero(),false);
  require(!calibration.locked,"moving/unsupported data cannot calibrate gravity");
  for(int i=0;i<=120;++i){auto value=calibration.update(3+i*.005,V3(0,0,9.8),Q::Identity(),V3::Zero(),true);if(value)estimate=value;}
  require(calibration.locked&&estimate&&std::abs(*estimate-9.8)<1e-10,"Gazebo 9.8 specific force calibrated");
  ImuAcceleration preprocess;preprocess.setGravity(*estimate);Eigen::Isometry3d mount=Eigen::Isometry3d::Identity();std::array<double,9> cov{};
  preprocess.update(1.,V3(0,0,9.8),V3::Zero(),Q::Identity(),mount,cov);
  auto value=preprocess.update(1.005,V3(0,0,9.8),V3::Zero(),Q::Identity(),mount,cov);
  require(value&&value->body.norm()<1e-10,"calibrated raw IMU removes actual gravity exactly");
  StationaryGravity invalid;
  for(int i=0;i<=200;++i)invalid.update(1+i*.005,V3::Zero(),Q::Identity(),V3::Zero(),true);
  require(!invalid.locked,"gravity-free input cannot masquerade as specific force");
  require(invalid.status.find("mismatch")!=std::string::npos,"wrong IMU gravity convention diagnosed");
  StationaryGravity tilted;
  for(int i=0;i<=200;++i)tilted.update(1+i*.005,V3(1.,0.,9.8),Q::Identity(),V3::Zero(),true);
  require(!tilted.locked,"wrong gravity frame cannot be calibrated as a magnitude");
 }
 // Full corrected dataflow with a real 9.8 input and initially configured 9.80665.
 {
  DorabCore filter;ImuAcceleration preprocess;StationaryGravity calibration;
  Eigen::Isometry3d mount=Eigen::Isometry3d::Identity();std::array<double,9> cov{};
  double worst=0.;
  for(int i=0;i<=2000;++i){double t=1+i*.005;
   auto value=preprocess.update(t,V3(0,0,9.8),V3::Zero(),Q::Identity(),mount,cov);
   if(!value)continue;
   auto g=calibration.update(t,V3(0,0,9.8),Q::Identity(),V3::Zero(),i>=100);
   if(g)preprocess.setGravity(*g);
   DorabEvent e;e.time=t;e.acceleration=value->body;filter.apply(e);
   if(i%4==0)filter.apply(height(t));if(i%10==0)filter.apply(lidar(t));
   worst=std::max(worst,std::abs(filter.output().position.z()));
  }
  require(calibration.locked&&std::abs(preprocess.gravity()-9.8)<1e-10,"calibrated g reaches real preprocessing");
  require(worst<.005&&std::abs(filter.output().position.z())<.002,"complete raw IMU to odometry chain stable for 10s");
  std::cout<<"raw_9.8 complete chain z_10s="<<filter.output().position.z()<<" max_abs_z="<<worst<<" m\n";
 }
 // Small residuals grow without a vertical observation. Height must constrain
 // them even when the contact-anchor model has no admissible kinematic interval.
 for(double bias:{-.00665,-.12,.12}){
  DorabCore filter;double maximum=0.;
  for(int i=0;i<=2000;++i){double t=1+i*.005;filter.apply(imu(t,bias));
   if(i%10==0)filter.apply(lidar(t));
   if(i%4==0)filter.apply(height(t));
   maximum=std::max(maximum,std::abs(filter.output().position.z()));
  }
  auto out=filter.output();
  std::cout<<std::setprecision(9)<<"stationary bias_z="<<bias<<" z_10s="<<out.position.z()
      <<" max_abs_z="<<maximum<<" vz="<<out.velocity_body.z()<<"\n";
  require(std::abs(out.position.z())<.1,"10s stationary position drift below 0.1m");
  require(maximum<.1,"no hidden large stationary excursion");
  require(std::abs(out.velocity_body.z())<.03,"stationary vertical speed bounded");
  require(filter.verticalSource()=="supported_height"&&filter.height_updates>0,"supported-height fallback really used");
  covariance(out);
 }
 // Weak/noisy supported height still bounds a static vertical bias.
 {
  DorabCore filter;double worst=0.;
  for(int i=0;i<=2000;++i){double t=1+i*.005;filter.apply(imu(t,-.12));
   if(i%4==0){auto e=height(t,.015*std::sin(17*t)+.01*std::sin(31*t));e.height_variance=.018;filter.apply(e);}
   if(i%10==0)filter.apply(lidar(t));worst=std::max(worst,std::abs(filter.output().position.z()));
  }
  require(worst<.1,"weak noisy support height keeps 10s stationary drift within 0.1m");
  covariance(filter.output());
 }
 // A normal contact plane uses the existing model; correlated height is not
 // added a second time. Contact loss then switches to the height measurement.
 {
  DorabCore filter;
  for(int i=0;i<=2400;++i){double t=1+i*.005;filter.apply(imu(t,-.05));
   if(i%4==0){filter.apply(feet(t,i<=400?.8:0.));filter.apply(height(t));}
   if(i%10==0)filter.apply(lidar(t));
   if(i==400)require(filter.verticalSource()=="contact_plane","contact-plane source before support-model loss");
  }
  require(filter.height_redundant>0&&filter.height_updates>0,"both source paths exercised without double counting");
  require(filter.verticalSource()=="supported_height","height source after contact-anchor loss");
  require(std::abs(filter.output().position.z())<.02,"contact-model loss does not cause falling odometry");
 }
 // Height is a measurement of real vertical motion, not an output z=0 clamp.
 {
  DorabCore filter;double worst=0.;
  for(int i=0;i<=2000;++i){double dt=i*.005,t=1+dt,z=.08*std::sin(1.5*dt),az=-2.25*z;
   filter.apply(imu(t,az));if(i%4==0)filter.apply(height(t,z));if(i%10==0)filter.apply(lidar(t,.2));
   if(dt>1.)worst=std::max(worst,std::abs(filter.output().position.z()-z));
  }
  std::cout<<"vertical motion max tracking error="<<worst<<" m\n";
  require(worst<.025,"real 8cm crouch/stand motion preserved");
  require(std::abs(filter.output().position.x()-2.)<.05,"height fallback does not spoil horizontal motion");
  covariance(filter.output());
 }
 // Loss of height evidence must allow real freefall, not hold the last height.
 {
  DorabCore filter;
  for(int i=0;i<=200;++i){double t=1+i*.005;filter.apply(imu(t));if(i%4==0)filter.apply(height(t));}
  for(int i=0;i<=100;++i)filter.apply(imu(2+i*.005,-9.81));
  require(std::abs(filter.output().position.z()+.5*9.81*.5*.5)<.01,"real freefall remains observable after height expiry");
  require(filter.verticalSource()=="inertial_only","expired height cannot claim z observability");
 }
 // The first height fixes a relative gauge; it does not erase a real earlier drop.
 {
  DorabCore filter;
  for(int i=0;i<=60;++i)filter.apply(imu(1+i*.005,-9.81));
  double before=filter.output().position.z();filter.apply(height(1.3));
  require(std::abs(filter.output().position.z()-before)<1e-10,"first support height preserves initial odom gauge");
 }
 // A single plausible-range height spike must not reset an established state.
 {
  DorabCore filter;
  for(int i=0;i<=200;++i){double t=1+i*.005;filter.apply(imu(t));if(i%4==0)filter.apply(height(t));}
  filter.apply(imu(2.02));filter.apply(height(2.02,.5));
  require(filter.height_rejected>0&&filter.height_recoveries==0,"single height outlier gated");
  require(std::abs(filter.output().position.z())<.01,"single outlier cannot move z");
 }
 // Disabling the flat-floor model also disables the supported-height fallback.
 {
  DorabConfig cfg;cfg.flat_ground=false;DorabCore filter(cfg);
  for(int i=0;i<=100;++i){double t=1+i*.005;filter.apply(imu(t,-9.81));if(i%4==0)filter.apply(height(t));}
  require(std::abs(filter.output().position.z()+.5*9.81*.5*.5)<1e-8,"non-flat-floor mode does not clamp motion");
  require(filter.height_updates==0,"disabled flat-floor model ignores height");
 }
 // Delayed height follows the same exact replay contract as IMU/lidar/contacts.
 {
  std::vector<DorabEvent> events;
  for(int i=0;i<=600;++i){double t=1+i*.005;events.push_back(imu(t,-.08));
   if(i%4==0)events.push_back(height(t));if(i%10==0)events.push_back(lidar(t));}
  DorabTimeline ordered,delayed;
  for(const auto& e:events)ordered.insert(e);
  std::vector<std::pair<double,DorabEvent>> arrivals;
  for(const auto& e:events)arrivals.emplace_back(e.time+(e.kind==DorabEventKind::Height?.075:0.),e);
  std::stable_sort(arrivals.begin(),arrivals.end(),[](const auto& a,const auto& b){return a.first<b.first;});
  for(const auto& item:arrivals)delayed.insert(item.second);
  auto a=ordered.state().output(),b=delayed.state().output();
  require((a.position-b.position).norm()<1e-10,"delayed height exact replay position");
  require((a.velocity_body-b.velocity_body).norm()<1e-10,"delayed height exact replay velocity");
  require((a.pose_covariance-b.pose_covariance).norm()<1e-10,"delayed height exact replay covariance");
  require(ordered.state().height_updates==delayed.state().height_updates,"height counters replayed consistently");
  auto bad=height(4.005);bad.height_variance=-1.;bool caught=false;
  try{delayed.insert(bad);}catch(...){caught=true;}
  require(caught,"invalid height variance rejected transactionally");
  require(delayed.insert(imu(4.005)),"history usable after rejected height");
  covariance(delayed.state().output());
 }
 std::cout<<"Vertical checks passed: "<<checks<<"\n";return 0;
 }catch(const std::exception& error){std::cerr<<"Vertical check failed: "<<error.what()<<"\n";return 1;}}
