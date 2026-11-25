// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/imu_acceleration.hpp"
#include <iostream>
#include <limits>
using namespace go1_odom;
int checks=0;
void require(bool value,const char* label){++checks;if(!value)throw std::runtime_error(label);}
void near(const V3& a,const V3& b,const char* label,double tolerance=1e-9){require((a-b).norm()<tolerance,label);}

// Synthesize a physical IMU reading from prescribed trunk acceleration and
// rotational motion. The IMU is deliberately mounted away from the trunk origin.
V3 reading(const V3& acceleration_world,const Q& world_from_body,const Eigen::Isometry3d& mount,
           const V3& omega_body=V3::Zero(),const V3& alpha_body=V3::Zero(),bool gravity=true){
  V3 a=world_from_body.conjugate()*acceleration_world+
    alpha_body.cross(mount.translation())+omega_body.cross(omega_body.cross(mount.translation()));
  if(gravity)a+=world_from_body.conjugate()*V3(0,0,9.80665);
  return mount.linear().transpose()*a;
}
int main(){try{
 std::array<double,9> covariance{};
 Eigen::Isometry3d mount=Eigen::Isometry3d::Identity();mount.translation()=V3(-.01592,-.06659,-.00617);
 mount.linear()=Q(Eigen::AngleAxisd(.4,V3::UnitY())*Eigen::AngleAxisd(-.2,V3::UnitX())).toRotationMatrix();
 const Q Q_BI(mount.linear());
 for(double roll:{0.,.3,1.5707963267948966,3.141592653589793}){
  for(double pitch:{0.,-.4}){
   Q q(Eigen::AngleAxisd(.7,V3::UnitZ())*Eigen::AngleAxisd(pitch,V3::UnitY())*Eigen::AngleAxisd(roll,V3::UnitX()));
   ImuAcceleration p;
   auto f=reading(V3::Zero(),q,mount);
   require(!p.update(1.,f,V3::Zero(),q*Q_BI,mount,covariance),"derivative warmup has no fake sample");
   auto e=p.update(1.005,f,V3::Zero(),q*Q_BI,mount,covariance);
   require(bool(e),"valid stationary sample accepted");
   near(e->body,V3::Zero(),"stationary arbitrary pose cancels gravity");
   near(e->world,V3::Zero(),"stationary world acceleration zero");
   require(std::isfinite(e->variance)&&e->variance>0,"positive conservative uncertainty");
  }
 }
 // Independent prescribed translation, not an acceleration integrated by this code.
 for(const V3& a:{V3(1.2,-.7,.4),V3(-2.,0.,0.),V3(0.,0.,-9.80665)}){
  ImuAcceleration p;Q q(Eigen::AngleAxisd(.7,V3::UnitX()));auto f=reading(a,q,mount);
  p.update(2.,f,V3::Zero(),q*Q_BI,mount,covariance);
  auto e=p.update(2.01,f,V3::Zero(),q*Q_BI,mount,covariance);
  require(bool(e),"translation accepted");near(e->world,a,"world translation and freefall signs correct");
 }
 // A fixed trunk center rotating with constant angular speed: lever-arm
 // centripetal acceleration must not be interpreted as trunk translation.
 {
  ImuAcceleration p;V3 w(0,0,2.);
  for(int i=0;i<30;++i){double t=i*.005;Q q(Eigen::AngleAxisd(2*t,V3::UnitZ()));
   auto e=p.update(3+t,reading(V3::Zero(),q,mount,w),mount.linear().transpose()*w,q*Q_BI,mount,covariance);
   if(i){require(bool(e),"rotating IMU accepted");near(e->world,V3::Zero(),"centripetal correction");}
  }
 }
 // Angular acceleration about a fixed axis has an exact backward difference.
 {
  ImuAcceleration p;const V3 alpha(0,0,3.);
  for(int i=0;i<30;++i){double t=i*.005;V3 w=alpha*t;Q q(Eigen::AngleAxisd(1.5*t*t,V3::UnitZ()));
   auto e=p.update(4+t,reading(V3::Zero(),q,mount,w,alpha),mount.linear().transpose()*w,q*Q_BI,mount,covariance);
   if(i){require(bool(e),"angular acceleration accepted");near(e->world,V3::Zero(),"tangential correction");}
  }
 }
 {
  AccelerationConfig c;c.includes_gravity=false;c.bias_imu=V3(.1,-.2,.3);ImuAcceleration p(c);
  Q q(Eigen::AngleAxisd(1.,V3::UnitY()));V3 a(.4,.5,.6);V3 f=reading(a,q,mount,V3::Zero(),V3::Zero(),false)+c.bias_imu;
  p.update(5.,f,V3::Zero(),q*Q_BI,mount,covariance);
  auto e=p.update(5.01,f,V3::Zero(),q*Q_BI,mount,covariance);
  require(bool(e),"gravity-free convention accepted");near(e->world,a,"configured bias and gravity-free input");
 }
 {
  AccelerationConfig c;c.filter_tau=.1;ImuAcceleration p(c);auto m=Eigen::Isometry3d::Identity();
  V3 f(0,0,c.gravity);p.update(6.,f,V3::Zero(),Q::Identity(),m,covariance);
  p.update(6.01,f,V3::Zero(),Q::Identity(),m,covariance);
  auto e=p.update(6.02,f+V3(1,0,0),V3::Zero(),Q::Identity(),m,covariance);
  near(e->body,V3(1,0,0),"raw corrected channel preserves acceleration step");
  near(e->filtered_world,V3(1-std::exp(-.1),0,0),"documented causal filter response");
  require(!p.update(6.02,f,V3::Zero(),Q::Identity(),m,covariance),"duplicate rejected");
  require(!p.update(6.01,f,V3::Zero(),Q::Identity(),m,covariance),"out-of-order rejected");
  require(!p.update(7.,f,V3::Zero(),Q::Identity(),m,covariance),"gap restarts derivative");
  e=p.update(7.01,f,V3::Zero(),Q::Identity(),m,covariance);
  near(e->filtered_world,V3::Zero(),"gap clears filter history");
  auto bad=covariance;bad[0]=-1;require(!p.update(7.02,f,V3::Zero(),Q::Identity(),m,bad),"unavailable flag rejected");
  bad=covariance;bad[1]=1;require(!p.update(7.02,f,V3::Zero(),Q::Identity(),m,bad),"asymmetry rejected");
  bad=covariance;bad[4]=-1;require(!p.update(7.02,f,V3::Zero(),Q::Identity(),m,bad),"negative covariance rejected");
  bad=covariance;bad[4]=std::numeric_limits<double>::quiet_NaN();
  require(!p.update(7.02,f,V3::Zero(),Q::Identity(),m,bad),"NaN covariance rejected");
  require(!p.update(7.02,V3(NAN,0,0),V3::Zero(),Q::Identity(),m,covariance),"NaN acceleration rejected");
  require(!p.update(7.02,f,V3::Zero(),Q(0,0,0,0),m,covariance),"invalid orientation rejected");
  require(!p.update(7.02,f,V3(NAN,0,0),Q::Identity(),m,covariance),"invalid gyro rejected");
  p.update(8.,f,V3::Zero(),Q::Identity(),m,covariance);
  require(!p.update(8.000001,f,V3::Zero(),Q::Identity(),m,covariance),"tiny dt rejected");
  auto valid=p.update(8.01,f,V3::Zero(),Q::Identity(),m,covariance);
  require(bool(valid),"tiny dt did not corrupt derivative history");
  auto correlated=covariance;correlated[0]=correlated[4]=correlated[8]=.1;correlated[1]=correlated[3]=.05;
  auto uncertain=p.update(8.02,f,V3::Zero(),Q::Identity(),m,correlated);
  require(uncertain->variance>valid->variance,"known input covariance affects uncertainty");
  auto after=p.update(8.03,f,V3::Zero(),Q::Identity(),m,covariance);
  require(after->filtered_variance>after->variance,"filtered uncertainty retains previous noisy samples");
  require(after->filtered_variance<uncertain->variance,"past noise influence decays");
 }
 {
  AccelerationConfig c;c.filter_tau=-1;bool rejected=false;try{ImuAcceleration p(c);}catch(...){rejected=true;}
  require(rejected,"invalid parameters rejected");
 }
 std::cout<<"Acceleration checks passed: "<<checks<<"\n";
 return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
