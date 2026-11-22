// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/contact_kinematics.hpp"
#include <iostream>
#include <limits>
using namespace go1_odom;
int checks=0;
void require(bool ok,const char* message){++checks;if(!ok)throw std::runtime_error(message);}

V3 inverseFoot(const Geometry& geometry,int leg,const V3& target,V3 angles=V3(0,.85,-1.7)) {
  for(int iteration=0;iteration<30;++iteration){
    auto f=foot(geometry,leg,angles);V3 error=target-f.position;
    if(error.norm()<1e-12)return angles;
    angles+=f.jacobian.fullPivLu().solve(error);
  }
  throw std::runtime_error("synthetic inverse kinematics did not converge");
}
Q rotating(double t){
  double s=t-1.;
  return Q(Eigen::AngleAxisd(.3*s,V3::UnitZ())*
    Eigen::AngleAxisd(.04*std::sin(23*s),V3::UnitY())*
    Eigen::AngleAxisd(.07*std::sin(30*s),V3::UnitX()));
}
V3 angularVelocity(double t){
  double h=1e-6;Q delta=rotating(t-h).conjugate()*rotating(t+h);
  Eigen::AngleAxisd angle(delta);return angle.axis()*angle.angle()/(2*h);
}

int main(){try{
 ContactKinematicsConfig config;Geometry geometry;
 History<ContactSample> contact;
 for(int i=0;i<=40;++i)contact.add({1.+i*.001,false,30.});
 auto c=contactInterval(contact,1.04);
 require(bool(c)&&std::abs(c->start-1.01)<1e-9,"force evidence admitted without binary debounce");
 require(c->coverage>.999&&c->confidence>.8,"stable force confidence");
 require(!contactInterval(contact,1.12),"stale contact cannot become a fresh measurement");
 History<ContactSample> short_contact;
 for(int i=0;i<=40;++i)short_contact.add({1.+i*.001,false,i>=32?30.:0.});
 c=contactInterval(short_contact,1.04);
 require(bool(c)&&std::abs(1.04-c->start-.008)<1e-8,"short stance uses adaptive interval");
 require(!continuousSupport(short_contact,1.01,1.04,.04),"old binary full-window gate would reject short stance");
 History<ContactSample> chattering;
 for(int i=0;i<=40;++i)chattering.add({1.+i*.001,false,i%2?0.:30.});
 c=contactInterval(chattering,1.04);
 require(bool(c)&&c->coverage>.45&&c->coverage<.55,"one millisecond force chatter remains weighted evidence");
 require(c->confidence>0&&c->confidence<.6,"chatter lowers confidence");
 History<ContactSample> missing;
 missing.add({1.,true,30});missing.add({1.05,true,30});
 require(!contactInterval(missing,1.051),"unknown time gap is not bridged as ground support");
 History<ContactSample> airborne;
 for(int i=0;i<=40;++i)airborne.add({1.+i*.001,false,0.});
 require(!contactInterval(airborne,1.04),"airborne feet cannot constrain base velocity");

 std::array<FootVelocity,4> observations;
 for(auto& o:observations){o.confidence=1.;o.velocity=V3(.1,0,0);o.height=.29;o.height_valid=true;}
 auto fused=fuseContactVelocities(observations,1.02,.03,config);
 require(bool(fused)&&fused->supports==4&&(fused->velocity-V3(.1,0,0)).norm()<1e-10,"four supported legs fused");
 double normal_variance=fused->variance.x();
 observations[0].velocity=V3(1.,0,0);
 fused=fuseContactVelocities(observations,1.02,.03,config);
 require(bool(fused)&&fused->supports==4,"slipping contact does not discard the full estimate");
 require(fused->weights[0]>0&&fused->weights[0]<fused->weights[1],"slipping contact retains a smaller positive weight");
 require((fused->velocity-V3(.1,0,0)).norm()<.061,"robust weights limit outlier influence");
 require(fused->variance.x()>normal_variance,"disagreement increases uncertainty");
 for(auto& o:observations)o.confidence=0;
 observations[0].confidence=observations[1].confidence=1.;
 observations[0].velocity=V3(0,.4,0);observations[1].velocity=V3(0,-.4,0);
 fused=fuseContactVelocities(observations,1.02,.03,config);
 require(bool(fused)&&fused->supports==2&&fused->weights[0]>0&&fused->weights[1]>0,
         "disagreeing support pair stays in measurement with uncertainty");
 require(fused->variance.y()>.1,"conflicting lateral estimates have large lateral variance");
 require(fused->velocity.norm()<1e-10,"symmetric contact disagreement does not invent directed motion");
 observations[1].confidence=0;observations[0].velocity=V3(.12,0,0);
 fused=fuseContactVelocities(observations,1.02,.03,config);
 require(bool(fused)&&fused->supports==1&&std::abs(fused->velocity.x()-.12)<1e-9,"single support is retained");
 require(fused->variance.x()>normal_variance,"single support has weaker confidence");
 observations[0].height_valid=false;
 fused=fuseContactVelocities(observations,1.02,.03,config);
 require(bool(fused)&&!fused->height_valid,"invalid height does not remove velocity information");

 History<JointSample> joints_history;History<ImuSample> imu_history;
 std::array<History<ContactSample>,4> contacts;
 Eigen::Matrix<double,12,1> standing;
 for(int leg=0;leg<4;++leg)standing.segment<3>(3*leg)=V3(0,.85,-1.7);
 // Simulated encoder positions: all world feet fixed, rotating/rocking torso
 // and a known translational velocity. No reported joint velocity is trusted.
 V3 translation(.12,-.03,.01);
 for(int i=0;i<=80;++i){
  double t=1.+i*.001;Q orientation=rotating(t);JointSample js;js.time=t;js.dq.setConstant(.5);
  for(int leg=0;leg<4;++leg){
   V3 anchor=foot(geometry,leg,standing.segment<3>(3*leg)).position;
   js.q.segment<3>(3*leg)=inverseFoot(geometry,leg,orientation.conjugate()*(anchor-translation*(t-1.)));
   contacts[leg].add({t,false,30.});
  }
  joints_history.add(js);
  if(i%5==0)imu_history.add({t,orientation,angularVelocity(t)});
 }
 auto result=estimateContactKinematics(geometry,joints_history,imu_history,contacts,1.06,config);
 require(bool(result.estimate),"rotating and translating fixed-contact motion estimated");
 auto est=*result.estimate;V3 expected=rotating(est.time).conjugate()*translation;
 double new_error=(est.velocity-expected).norm();
 require(new_error<1e-7,"interval orientation and foot displacements recover body velocity");
 require(std::abs(est.time-1.045)<1e-8&&std::abs(est.window-.03)<1e-8,"measurement stamped at interval midpoint");
 History<JointSample> old_interval;
 for(const auto& row:joints_history.samples)if(row.time<=1.06+1e-9)old_interval.add(row);
 auto difference=positionVelocity(old_interval);auto end_imu=imuAt(imu_history,1.06);
 auto legacy=estimateLegs(geometry,difference->sample,*end_imu,{true,true,true,true},10.);
 require(bool(legacy),"legacy reference available for the same measured interval");
 double old_error=(legacy->velocity-rotating(1.06).conjugate()*translation).norm();
 require(old_error>.03,"regression exposes endpoint gyro versus interval derivative error");
 std::cout<<"Rocking/turning synthetic velocity error: interval="<<new_error<<" m/s; legacy="<<old_error<<" m/s\n";
 require(!imuAt(imu_history,1.09),"no extrapolation of future IMU");
 require(!jointAt(joints_history,.99),"no extrapolation of past joints");
 auto before=imuAt(imu_history,1.0325);
 require(bool(before)&&std::abs(before->orientation.norm()-1)<1e-12,"interpolated orientation normalized");
 auto q_at=jointAt(joints_history,1.0325);
 require(bool(q_at)&&q_at->q.allFinite(),"timestamped joint interpolation");
 auto corrupt=joints_history;
 for(auto& row:corrupt.samples)if(row.time>1.045)row.q[0]+=4.;
 auto partial=estimateContactKinematics(geometry,corrupt,imu_history,contacts,1.06,config);
 require(bool(partial.estimate)&&partial.estimate->supports==3,"one invalid joint jump does not remove three usable legs");
 require((partial.estimate->velocity-expected).norm()<1e-7,"remaining supporting legs recover motion after one invalid leg");
 for(auto& row:corrupt.samples)if(row.time>1.045)for(int leg=1;leg<4;++leg)row.q[3*leg]+=4.;
 auto corrupt_all=estimateContactKinematics(geometry,corrupt,imu_history,contacts,1.06,config);
 require(!corrupt_all.estimate&&corrupt_all.status==KinematicStatus::InvalidJointMotion,"all invalid legs reported explicitly");

 // Rotating in place with alternating diagonal supports. Touchdown windows
 // repeatedly become shorter than 30 ms; process 50 independent time slots.
 joints_history.clear();imu_history.clear();for(auto& h:contacts)h.clear();
 for(int i=0;i<=1200;++i){
  double t=1.+i*.001;Q orientation(Eigen::AngleAxisd(.3*(t-1.),V3::UnitZ()));
  JointSample js;js.time=t;js.dq.setConstant(.5);
  for(int leg=0;leg<4;++leg){
   V3 anchor=foot(geometry,leg,standing.segment<3>(3*leg)).position;
   js.q.segment<3>(3*leg)=inverseFoot(geometry,leg,orientation.conjugate()*anchor);
   double phase=std::fmod(t-1.+((leg==0||leg==3)?0.:.15),.3);
   contacts[leg].add({t,false,phase<.17?30.:0.});
  }
  joints_history.add(js);
  if(i%5==0)imu_history.add({t,orientation,V3(0,0,.3)});
  if(i>=700&&i<=1180&&i%20==0){
   // History intentionally retains its bounded production size.
   auto turn=estimateContactKinematics(geometry,joints_history,imu_history,contacts,t-.01,config);
   require(bool(turn.estimate),"kinematics retained at every 50 Hz turning sample");
   require(turn.estimate->velocity.norm()<1e-8,"turn compensation does not invent translation");
   require(turn.estimate->variance.allFinite()&&turn.estimate->variance.minCoeff()>0,"valid covariance at every turning sample");
  }
 }
 // No contact is explicitly a loss of observability, not an invented zero-speed
 // measurement. The separate EKF output continues its prediction at 50 Hz.
 for(auto& h:contacts){h.clear();for(int i=1150;i<=1200;++i)h.add({1.+i*.001,false,0.});}
 auto absent=estimateContactKinematics(geometry,joints_history,imu_history,contacts,2.19,config);
 require(!absent.estimate&&absent.status==KinematicStatus::NoContactWindow,"all airborne feet reported without fake velocity");
 for(auto& h:contacts){h.clear();h.add({2.19,false,30.});}
 auto short_velocity=estimateContactKinematics(geometry,joints_history,imu_history,contacts,2.19,config);
 auto independent_height=estimateSupportHeight(geometry,joints_history,imu_history,contacts,2.19,config);
 require(!short_velocity.estimate,"short new stance has no fabricated velocity history");
 require(bool(independent_height)&&independent_height->supports==4,"height survives missing velocity interval");
 require(independent_height->variance>0&&std::isfinite(independent_height->height),"independent height has finite value and variance");
 for(auto& h:contacts)h.clear();
 require(!estimateSupportHeight(geometry,joints_history,imu_history,contacts,2.19,config),"no height invented when contact is missing");
 joints_history.clear();imu_history.clear();
 for(int i=0;i<=40;++i){
  double t=3.+i*.001;JointSample js;js.time=t;js.q=standing;js.dq.setConstant(.5);joints_history.add(js);
  imu_history.add({t,Q::Identity(),V3(-1.85,0,0)});
  for(auto& h:contacts)h.add({t,false,30.});
 }
 auto stable_height=estimateSupportHeight(geometry,joints_history,imu_history,contacts,3.04,config);
 require(bool(stable_height)&&stable_height->supports==4,"reported gyro mismatch cannot reject supported height");
 auto stable_velocity=estimateContactKinematics(geometry,joints_history,imu_history,contacts,3.04,config);
 require(bool(stable_velocity.estimate)&&stable_velocity.estimate->velocity.norm()<1e-10,"orientation interval prevents false static velocity from bad gyro");
 auto derivative_static=positionVelocity(joints_history);
 require(!estimateLegs(geometry,derivative_static->sample,imu_history.samples.back(),{true,true,true,true}),
         "legacy gyro compensation reproduces loss of all leg estimates in static stance");
 std::cout<<checks<<" contact kinematics assertions passed\n";return 0;
 }catch(const std::exception& error){std::cerr<<error.what()<<" after "<<checks<<" checks\n";return 1;}}
