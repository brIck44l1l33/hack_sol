// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace go1_odom {
using V3=Eigen::Vector3d;
using Q=Eigen::Quaterniond;
inline constexpr std::array<const char*,4> legs={"FR","FL","RR","RL"};
inline constexpr std::array<const char*,3> joints={"hip","thigh","calf"};
inline bool validQuaternion(const Q& q) {return q.coeffs().allFinite() && q.norm()>.5 && q.norm()<1.5;}
inline double yaw(const Q& q) {auto R=q.normalized().toRotationMatrix();return std::atan2(R(1,0),R(0,0));}
inline double wrap(double a) {return std::atan2(std::sin(a),std::cos(a));}
inline double median(std::vector<double> v) {
  if(v.empty()) throw std::invalid_argument("empty median");
  std::sort(v.begin(),v.end());auto n=v.size();return n%2?v[n/2]:.5*(v[n/2]+v[n/2-1]);
}
struct Geometry {
  std::array<V3,4> hips={V3(.1881,-.04675,0),V3(.1881,.04675,0),V3(-.1881,-.04675,0),V3(-.1881,.04675,0)};
  std::array<double,4> lateral={-.08,.08,-.08,.08};
  double thigh=.213,calf=.213,foot_radius=.02;
};
struct Foot {V3 position;Eigen::Matrix3d jacobian;};
inline Foot foot(const Geometry& g,int i,const V3& q) {
  auto Rx=Eigen::AngleAxisd(q[0],V3::UnitX()).toRotationMatrix();
  auto Ry=Eigen::AngleAxisd(q[1],V3::UnitY()).toRotationMatrix();
  auto Rk=Eigen::AngleAxisd(q[1]+q[2],V3::UnitY()).toRotationMatrix();
  V3 shoulder=g.hips[i]+Rx*V3(0,g.lateral[i],0);
  V3 knee=shoulder+Rx*Ry*V3(0,0,-g.thigh);
  Foot f;f.position=knee+Rx*Rk*V3(0,0,-g.calf);
  f.jacobian.col(0)=V3::UnitX().cross(f.position-g.hips[i]);
  V3 axis=Rx*V3::UnitY();
  f.jacobian.col(1)=axis.cross(f.position-shoulder);
  f.jacobian.col(2)=axis.cross(f.position-knee);
  return f;
}
struct JointSample {double time;Eigen::Matrix<double,12,1> q,dq;};
inline std::optional<JointSample> jointSample(double stamp,const std::vector<std::string>& names,
 const std::vector<double>& q,const std::vector<double>& dq) {
  if(q.size()!=names.size() || dq.size()!=names.size() || !std::isfinite(stamp)) return {};
  JointSample out;out.time=stamp;
  for(int l=0;l<4;++l) for(int j=0;j<3;++j) {
    std::string name=std::string(legs[l])+"_"+joints[j]+"_joint";
    auto it=std::find(names.begin(),names.end(),name);
    if(it==names.end() || std::find(std::next(it),names.end(),name)!=names.end()) return {};
    auto k=std::distance(names.begin(),it);
    if(!std::isfinite(q[k]) || !std::isfinite(dq[k]) || std::abs(q[k])>7 || std::abs(dq[k])>100) return {};
    out.q[l*3+j]=q[k];out.dq[l*3+j]=dq[k];
  }
  return out;
}
template<class T> class History {
 public:
  std::deque<T> samples;
  void clear(){samples.clear();}
  bool add(const T& v) {
    if(!samples.empty() && v.time<=samples.back().time) return false;
    samples.push_back(v);
    while(samples.size()>512 || (!samples.empty() && v.time-samples.front().time>1.)) samples.pop_front();
    return true;
  }
  const T* atOrBefore(double t,double tolerance) const {
    for(auto it=samples.rbegin();it!=samples.rend();++it)
      if(it->time<=t+1e-6)return t-it->time<=tolerance?&*it:nullptr;
    return nullptr;
  }
  const T* nearest(double t,double tolerance) const {
    const T* best=nullptr;double error=tolerance;
    for(auto& v:samples) {double e=std::abs(v.time-t);if(e<=error){error=e;best=&v;}}
    return best;
  }
};
struct ImuSample {double time;Q orientation;V3 omega;};
struct JointDifference {JointSample sample;double start_time;double reported_error_rps;};
inline std::optional<JointDifference> positionVelocity(const History<JointSample>& history,
 double window=.03,double max_span=.1) {
  if(history.samples.empty()||window<=0||max_span<window)return {};
  const auto& current=history.samples.back();
  const auto* previous=history.atOrBefore(current.time-window,max_span-window+1e-6);
  if(!previous)return {};
  double dt=current.time-previous->time;
  if(dt<window*.5||dt>max_span)return {};
  auto out=current;out.dq=(current.q-previous->q)/dt;
  if(!out.dq.allFinite()||out.dq.cwiseAbs().maxCoeff()>100)return {};
  return JointDifference{out,previous->time,(out.dq-current.dq).norm()/std::sqrt(12.)};
}
struct ContactSample {double time;bool active;double force;};
inline bool continuousSupport(const History<ContactSample>& history,double start,double end,double timeout) {
  auto a=history.atOrBefore(start,timeout),b=history.atOrBefore(end,timeout);
  if(!a||!b||!a->active||!b->active)return false;
  double previous=a->time;
  for(const auto& v:history.samples)if(v.time>start&&v.time<=end){
    if(!v.active||v.time-previous>timeout)return false;
    previous=v.time;
  }
  return true;
}
class ContactGate {
 public:
  double on=1.0,off=.3,debounce=.02;
  bool active=false;double candidate_since=-1;bool candidate=false;double last_time=-1;
  void reset(){active=false;candidate_since=-1;last_time=-1;}
  ContactSample update(double time,double force) {
    if(last_time>=0 && time<last_time) {
      reset();
    }
    last_time=time;
    bool desired=active?force>off:force>=on;
    if(desired==active){candidate_since=-1;}
    else if(candidate_since<0 || desired!=candidate){candidate=desired;candidate_since=time;}
    else if(time-candidate_since>=debounce){active=desired;candidate_since=-1;}
    return {time,active,force};
  }
};
struct LegEstimate {V3 velocity;double height;double sigma;int supports;double residual;};
inline std::optional<LegEstimate> estimateLegs(const Geometry& g,const JointSample& js,
 const ImuSample& imu,const std::array<bool,4>& active,double max_residual=.15) {
  std::vector<V3> candidates;std::vector<double> heights;
  for(int i=0;i<4;++i) if(active[i]) {
    auto f=foot(g,i,js.q.segment<3>(3*i));
    V3 v=-f.jacobian*js.dq.segment<3>(3*i)-imu.omega.cross(f.position);
    if(!v.allFinite() || v.norm()>3.) continue;
    candidates.push_back(v);
    heights.push_back(-(imu.orientation.normalized()*f.position).z()+g.foot_radius);
  }
  if(candidates.empty()) return {};
  V3 center;
  for(int k=0;k<3;++k){std::vector<double> v;for(auto& x:candidates)v.push_back(x[k]);center[k]=median(v);}
  V3 sum=V3::Zero();std::vector<double> accepted_heights;int n=0;double residual=0;
  for(size_t i=0;i<candidates.size();++i) {
    double e=(candidates[i]-center).norm();
    if(e>max_residual) continue;
    sum+=candidates[i];residual+=e*e;++n;accepted_heights.push_back(heights[i]);
  }
  if(n==0) return {};
  double h=median(accepted_heights);
  if(h<.08 || h>.7) return {};
  residual=std::sqrt(residual/n);
  return LegEstimate{sum/n,h,.10+residual+(n==1?.15:0),n,residual};
}
// Contact messages may contain several substeps for the same collision pair.
// Take the maximum reaction as a contact indicator, never sum duplicated records.
inline double contactEvidence(const std::vector<V3>& reactions) {
  double result=0.;for(auto& f:reactions) if(f.allFinite())result=std::max(result,f.norm());return result;
}
} // namespace go1_odom
