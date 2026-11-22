// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "go1_odometry/core.hpp"
#include <iterator>
#include <utility>

namespace go1_odom {

// Interpolate measured samples only. Never extrapolate a missing sensor or
// relabel an old observation with a new timestamp.
inline std::optional<JointSample> jointAt(const History<JointSample>& h,double t,double max_gap=.02) {
  auto b=std::lower_bound(h.samples.begin(),h.samples.end(),t,
    [](const auto& value,double stamp){return value.time<stamp;});
  if(b!=h.samples.end()&&std::abs(b->time-t)<1e-8){auto out=*b;out.time=t;return out;}
  if(b==h.samples.begin()||b==h.samples.end())return {};
  auto a=std::prev(b);double dt=b->time-a->time;
  if(dt<=0||dt>max_gap)return {};
  double u=(t-a->time)/dt;JointSample out;
  out.time=t;out.q=(1-u)*a->q+u*b->q;out.dq=(1-u)*a->dq+u*b->dq;
  return out;
}

inline std::optional<ImuSample> imuAt(const History<ImuSample>& h,double t,double max_gap=.03) {
  auto b=std::lower_bound(h.samples.begin(),h.samples.end(),t,
    [](const auto& value,double stamp){return value.time<stamp;});
  if(b!=h.samples.end()&&std::abs(b->time-t)<1e-8){auto out=*b;out.time=t;return out;}
  if(b==h.samples.begin()||b==h.samples.end())return {};
  auto a=std::prev(b);double dt=b->time-a->time;
  if(dt<=0||dt>max_gap||!validQuaternion(a->orientation)||!validQuaternion(b->orientation))return {};
  double u=(t-a->time)/dt;
  return ImuSample{t,a->orientation.normalized().slerp(u,b->orientation.normalized()).normalized(),
                   (1-u)*a->omega+u*b->omega};
}

struct ContactInterval {
  double start=0,coverage=0,mean_force=0,confidence=0;
};

// Piecewise-constant force evidence, integrated by simulation time rather
// than number of messages. Debounce's binary flag is not a hard admission gate.
inline ContactInterval contactStatistics(const History<ContactSample>& h,double start,double end,
 double timeout,double force_threshold=.3,double force_scale=5.) {
  ContactInterval out;out.start=start;
  auto first=h.atOrBefore(start,timeout),last=h.atOrBefore(end,timeout);
  if(!first||!last||end<=start)return out;
  double right=end,on_time=0,force_sum=0;
  for(auto it=h.samples.rbegin();it!=h.samples.rend();++it){
    if(it->time>end)continue;
    double left=std::max(start,it->time),dt=right-left;
    if(dt<0||right-it->time>timeout+1e-8)return ContactInterval{};
    if(std::isfinite(it->force)&&it->force>force_threshold){on_time+=dt;force_sum+=dt*it->force;}
    if(left<=start+1e-8)break;
    right=it->time;
  }
  out.coverage=on_time/(end-start);
  out.mean_force=force_sum/std::max(on_time,1e-12);
  double freshness=std::clamp(1.-(end-last->time)/timeout,.1,1.);
  out.confidence=out.coverage*out.mean_force/(out.mean_force+force_scale)*freshness;
  return out;
}

inline std::optional<ContactInterval> contactInterval(const History<ContactSample>& h,double end,
 double preferred=.03,double minimum=.005,double timeout=.04,double gap_grace=.002,
 double force_threshold=.3,double force_scale=5.) {
  if(preferred<minimum||minimum<=0||timeout<=0||gap_grace<0||h.samples.empty())return {};
  if(!h.atOrBefore(end,timeout))return {};
  double lower=end-preferred,right=end,start=end,off_time=0,off_end=end;
  bool have_interval=false;
  for(auto it=h.samples.rbegin();it!=h.samples.rend();++it){
    if(it->time>end)continue;
    double left=std::max(lower,it->time),dt=right-left;
    if(dt<0||right-it->time>timeout+1e-8)break;
    bool on=std::isfinite(it->force)&&it->force>force_threshold;
    if(!on){
      if(off_time<=0)off_end=right;
      off_time+=dt;
      if(off_time>gap_grace+1e-8){start=off_end;break;}
    }else off_time=0;
    start=left;have_interval=true;
    if(left<=lower+1e-8)break;
    right=it->time;
  }
  if(!have_interval||end-start<minimum-1e-8)return {};
  auto stats=contactStatistics(h,start,end,timeout,force_threshold,force_scale);
  if(stats.confidence<=0)return {};
  return stats;
}

struct ContactKinematicsConfig {
  double preferred_window=.03,minimum_window=.005,contact_timeout=.04,contact_gap_grace=.002;
  double force_threshold=.3,force_scale=5.,huber_mps=.15,base_sigma=.10;
  double joint_max_gap=.02,imu_max_gap=.03;
};
struct FootVelocity {
  V3 velocity=V3::Zero();double confidence=0,height=0;bool height_valid=false;
};
struct ContactLegEstimate {
  double time=0,window=0,height=0,height_variance=0;
  bool height_valid=false;
  V3 velocity=V3::Zero(),variance=V3::Ones(),omega=V3::Zero();
  int supports=0;double residual=0,mean_confidence=0;
  std::array<double,4> weights{},coverage{};
};

inline double weightedMedian(std::vector<std::pair<double,double>> values) {
  std::sort(values.begin(),values.end());double sum=0,cumulative=0;
  for(const auto& x:values)sum+=x.second;
  for(size_t i=0;i<values.size();++i){
    cumulative+=values[i].second;
    if(std::abs(cumulative-.5*sum)<=1e-12*sum&&i+1<values.size())
      return .5*(values[i].first+values[i+1].first);
    if(cumulative>.5*sum)return values[i].first;
  }
  return values.back().first;
}

struct SupportHeight {double time=0,height=0,variance=0;int supports=0;};
// Height requires a current supported configuration, not a valid finite-
// difference velocity interval. Gyro and joint velocity are intentionally absent.
inline std::optional<SupportHeight> estimateSupportHeight(const Geometry& geometry,
 const History<JointSample>& joints_history,const History<ImuSample>& imu_history,
 const std::array<History<ContactSample>,4>& contacts,double t,const ContactKinematicsConfig& config) {
  auto js=jointAt(joints_history,t,config.joint_max_gap);
  auto im=imuAt(imu_history,t,config.imu_max_gap);
  if(!js||!im)return {};
  std::vector<std::pair<double,double>> values;double total=0;
  for(int leg=0;leg<4;++leg){
    auto contact=contacts[leg].atOrBefore(t,config.contact_timeout);
    if(!contact||!std::isfinite(contact->force)||contact->force<=config.force_threshold)continue;
    auto f=foot(geometry,leg,js->q.segment<3>(3*leg));
    double height=-(im->orientation*f.position).z()+geometry.foot_radius;
    if(!std::isfinite(height)||height<.08||height>.7)continue;
    double weight=contact->force/(contact->force+config.force_scale)*
      std::clamp(1.-(t-contact->time)/config.contact_timeout,.1,1.);
    values.push_back({height,weight});total+=weight;
  }
  if(values.empty())return {};
  double height=weightedMedian(values),scatter=0;
  for(const auto& item:values)scatter+=item.second*std::pow(item.first-height,2);
  return SupportHeight{t,height,.0009/std::max(total/values.size(),.05)+scatter/total,
                       static_cast<int>(values.size())};
}

// All finite contact-supported observations keep a positive weight. When legs
// disagree, increase uncertainty instead of discarding the whole measurement.
inline std::optional<ContactLegEstimate> fuseContactVelocities(const std::array<FootVelocity,4>& obs,
 double stamp,double window,const ContactKinematicsConfig& config) {
  ContactLegEstimate out;out.time=stamp;out.window=window;
  double confidence_sum=0;
  for(const auto& x:obs)if(x.confidence>0&&x.velocity.allFinite()){
    ++out.supports;confidence_sum+=x.confidence;
  }
  if(out.supports==0||window<=0)return {};
  out.mean_confidence=confidence_sum/out.supports;
  V3 center;
  for(int axis=0;axis<3;++axis){
    std::vector<std::pair<double,double>> values;
    for(const auto& x:obs)if(x.confidence>0&&x.velocity.allFinite())values.push_back({x.velocity[axis],x.confidence});
    center[axis]=weightedMedian(values);
  }
  double sum=0;
  for(int iteration=0;iteration<4;++iteration){
    V3 combined=V3::Zero();sum=0;
    for(size_t i=0;i<obs.size();++i){
      if(obs[i].confidence<=0||!obs[i].velocity.allFinite()){out.weights[i]=0;continue;}
      double error=(obs[i].velocity-center).norm();
      double robust=std::min(1.,config.huber_mps/std::max(error,1e-12));
      out.weights[i]=obs[i].confidence*robust;
      combined+=out.weights[i]*obs[i].velocity;sum+=out.weights[i];
    }
    if(sum<=0)return {};
    center=combined/sum;
  }
  out.velocity=center;
  V3 scatter=V3::Zero();std::vector<std::pair<double,double>> heights;
  for(size_t i=0;i<obs.size();++i)if(out.weights[i]>0){
    out.weights[i]/=sum;
    V3 d=obs[i].velocity-center;scatter+=out.weights[i]*d.cwiseProduct(d);
    if(obs[i].height_valid)heights.push_back({obs[i].height,out.weights[i]});
  }
  out.residual=std::sqrt(scatter.sum());
  double sigma=config.base_sigma*std::sqrt(std::max(1.,config.preferred_window/window)) /
    std::sqrt(std::max(out.mean_confidence,.05))+(out.supports==1?.15:0);
  // Fast, inconsistent contact motion is weak evidence, not a confident velocity.
  sigma+=std::max(0.,center.norm()-1.);
  out.variance=scatter+V3::Constant(sigma*sigma);
  if(!heights.empty()){
    out.height=weightedMedian(heights);out.height_valid=true;double spread=0,weight=0;
    for(const auto& h:heights){spread+=h.second*std::pow(h.first-out.height,2);weight+=h.second;}
    out.height_variance=.0009/std::max(out.mean_confidence,.05)+spread/weight;
  }
  return out;
}

enum class KinematicStatus {Measured,MissingJoints,MissingImu,NoContactWindow,InvalidJointMotion};
inline const char* kinematicStatus(KinematicStatus s) {
  switch(s){
   case KinematicStatus::Measured:return "measured";
   case KinematicStatus::MissingJoints:return "waiting for timestamped joint positions";
   case KinematicStatus::MissingImu:return "waiting for interpolated IMU orientation";
   case KinematicStatus::NoContactWindow:return "no observed contact interval of sufficient duration";
   case KinematicStatus::InvalidJointMotion:return "invalid joint position jump";
  }
  return "unknown";
}
struct ContactKinematicsResult {
  KinematicStatus status=KinematicStatus::NoContactWindow;
  std::optional<ContactLegEstimate> estimate;
};

inline ContactKinematicsResult estimateContactKinematics(const Geometry& geometry,
 const History<JointSample>& joints_history,const History<ImuSample>& imu_history,
 const std::array<History<ContactSample>,4>& contacts,double end,const ContactKinematicsConfig& config) {
  auto b=jointAt(joints_history,end,config.joint_max_gap);
  if(!b)return {KinematicStatus::MissingJoints,{}};
  auto ib=imuAt(imu_history,end,config.imu_max_gap);
  if(!ib)return {KinematicStatus::MissingImu,{}};
  std::array<bool,4> available{};double start=end-config.preferred_window;bool any=false;
  for(int leg=0;leg<4;++leg){
    auto interval=contactInterval(contacts[leg],end,config.preferred_window,config.minimum_window,
      config.contact_timeout,config.contact_gap_grace,config.force_threshold,config.force_scale);
    if(interval){available[leg]=true;any=true;start=std::max(start,interval->start);}
  }
  if(!any)return {KinematicStatus::NoContactWindow,{}};
  double dt=end-start,mid=.5*(start+end);
  auto a=jointAt(joints_history,start,config.joint_max_gap),m=jointAt(joints_history,mid,config.joint_max_gap);
  if(!a||!m)return {KinematicStatus::MissingJoints,{}};
  auto ia=imuAt(imu_history,start,config.imu_max_gap),im=imuAt(imu_history,mid,config.imu_max_gap);
  if(!ia||!im)return {KinematicStatus::MissingImu,{}};
  if(dt<config.minimum_window-1e-8)return {KinematicStatus::NoContactWindow,{}};
  std::array<FootVelocity,4> observations{};std::array<double,4> coverage{};bool invalid_motion=false;
  for(int leg=0;leg<4;++leg)if(available[leg]){
    auto qa=a->q.segment<3>(3*leg),qb=b->q.segment<3>(3*leg),qm=m->q.segment<3>(3*leg);
    if(!qa.allFinite()||!qb.allFinite()||!qm.allFinite()||((qb-qa)/dt).cwiseAbs().maxCoeff()>100.){
      invalid_motion=true;continue; // one invalid leg does not suppress the others
    }
    auto support=contactStatistics(contacts[leg],start,end,config.contact_timeout,
      config.force_threshold,config.force_scale);
    auto fa=foot(geometry,leg,a->q.segment<3>(3*leg));
    auto fb=foot(geometry,leg,b->q.segment<3>(3*leg));
    auto fm=foot(geometry,leg,m->q.segment<3>(3*leg));
    // A fixed contact implies p_b - p_a = R_a*f(q_a) - R_b*f(q_b).
    // Both rotations and encoder positions cover exactly the SAME interval.
    auto& obs=observations[leg];
    obs.velocity=im->orientation.conjugate()*(ia->orientation*fa.position-ib->orientation*fb.position)/dt;
    obs.confidence=support.confidence;coverage[leg]=support.coverage;
    obs.height=-(im->orientation*fm.position).z()+geometry.foot_radius;
    obs.height_valid=std::isfinite(obs.height)&&obs.height>=.08&&obs.height<=.7;
  }
  auto estimate=fuseContactVelocities(observations,mid,dt,config);
  if(!estimate)return {invalid_motion?KinematicStatus::InvalidJointMotion:KinematicStatus::NoContactWindow,{}};
  estimate->coverage=coverage;estimate->omega=im->omega;
  return {KinematicStatus::Measured,estimate};
}
}  // namespace go1_odom
