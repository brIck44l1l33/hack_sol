// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/inekf_core.hpp"
#include <Eigen/Eigenvalues>
#include <iostream>
#include <chrono>
#include <limits>
using namespace go1_odom;
int checks=0;
void require(bool v,const char* message){++checks;if(!v)throw std::runtime_error(message);}
void near(const V3& a,const V3& b,double tolerance,const char* message){require((a-b).norm()<tolerance,message);}
std::array<V3,4> nominal={V3(.1881,-.12675,-.28),V3(.1881,.12675,-.28),V3(-.1881,-.12675,-.28),V3(-.1881,.12675,-.28)};
DorabEvent imu(double t,Q q=Q::Identity(),V3 w=V3::Zero(),V3 a=V3::Zero()){
  DorabEvent e;e.time=t;e.kind=DorabEventKind::Imu;e.orientation=q;e.omega=w;e.acceleration=a;return e;
}
DorabEvent feet(double t,Q q=Q::Identity(),double confidence=.8){
  DorabEvent e;e.time=t;e.kind=DorabEventKind::Kinematics;e.orientation=q;
  for(int j=0;j<4;++j)e.feet[j]={nominal[j],confidence};
  return e;
}
DorabEvent laser(double t,Eigen::Vector2d v=Eigen::Vector2d::Zero()){
  DorabEvent e;e.time=t;e.kind=DorabEventKind::Lidar;e.velocity=v;return e;
}
void validCovariance(const DorabOutput& out){
  require(out.position.allFinite()&&out.velocity_body.allFinite(),"finite output");
  require(std::abs(out.orientation.norm()-1)<1e-10,"normalized orientation");
  for(const auto& P:{out.pose_covariance,out.twist_covariance}){
    require(P.isApprox(P.transpose(),1e-9),"symmetric output covariance");
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> eigen(P);
    require(eigen.eigenvalues().minCoeff()>-1e-9,"positive-semidefinite output covariance");
  }
}
std::vector<DorabEvent> walking(bool circle){
  std::vector<DorabEvent> result;std::array<V3,4> anchors=nominal;std::array<bool,4> previous{};
  for(int i=0;i<=1200;++i){double dt=i*.005,t=1+dt;double yaw=circle?.2*dt:0.;Q q(Eigen::AngleAxisd(yaw,V3::UnitZ()));
    V3 p=circle?V3(std::sin(.2*dt),1-std::cos(.2*dt),0):V3(.2*dt,0,0);
    V3 a=circle?V3(-.04*std::sin(.2*dt),.04*std::cos(.2*dt),0):V3::Zero();
    result.push_back(imu(t,q,V3(0,0,circle?.2:0.),q.conjugate()*a));
    if(i%4==0){auto e=feet(t,q);
      for(int leg=0;leg<4;++leg){
        bool stance=(int(dt/.24)+(leg==0||leg==3?0:1))%2==0;
        if(stance&&!previous[leg])anchors[leg]=p+q*nominal[leg];
        e.feet[leg].confidence=stance?.8:0.;e.feet[leg].position=q.conjugate()*(anchors[leg]-p);
        previous[leg]=stance;
      }result.push_back(e);
    }
    if(i%10==0)result.push_back(laser(t,Eigen::Vector2d(.2,0)));
  }return result;
}
int main(){try{
  auto started=std::chrono::steady_clock::now();
  {
    DorabTimeline t;
    for(int i=0;i<=800;++i){double stamp=1+i*.005;t.insert(imu(stamp));if(i%4==0)t.insert(feet(stamp));
      if(i%10==0)t.insert(laser(stamp));}
    auto out=t.state().output();near(out.position,V3::Zero(),1e-9,"stationary position");near(out.velocity_body,V3::Zero(),1e-9,"stationary velocity");
    require(t.state().supports()==4&&t.state().groundObserved(),"contacts and flat-ground model active");validCovariance(out);
    require(t.historySize()<300,"bounded one-second replay history");
    require(!t.insert(imu(1.))&&t.too_old==1,"expired data rejected");
    require(!t.insert(imu(5.))&&t.duplicates==1,"duplicate data rejected");
    auto size=t.historySize();auto invalid=imu(5.005);invalid.acceleration.x()=NAN;bool caught=false;
    try{t.insert(invalid);}catch(...){caught=true;}
    require(caught&&t.historySize()==size,"invalid event does not corrupt history");
    require(t.insert(imu(5.005)),"good event accepted after malformed one");
  }
  // Upside down, including FALSE positive contact flags and wildly moving legs.
  // Orientation/geometry checks must remove the invalid stationary-foot model.
  {
    DorabTimeline t;Q q(Eigen::AngleAxisd(3.141592653589793,V3::UnitX()));
    for(int i=0;i<=600;++i){double stamp=1+i*.005;t.insert(imu(stamp,q));
      if(i%4==0){auto e=feet(stamp,q);for(int j=0;j<4;++j){e.feet[j].position.x()+=.15*std::sin(15*stamp+j);e.feet[j].position.z()+=.1*std::cos(12*stamp+j);}t.insert(e);}
    }
    require(t.state().supports()==0,"upside-down false contacts excluded");
    near(t.state().output().position,V3::Zero(),1e-8,"flailing legs cannot create upside-down displacement");validCovariance(t.state().output());
  }
  {
    DorabTimeline t;
    for(int i=0;i<=100;++i)t.insert(imu(1+i*.005,Q::Identity(),V3::Zero(),V3(0,0,-9.81)));
    near(t.state().output().position,V3(0,0,-.5*9.81*.5*.5),1e-8,"real freefall not frozen");
    near(t.state().output().velocity_body,V3(0,0,-9.81*.5),1e-8,"freefall velocity");
  }
  {
    DorabTimeline t;
    for(int i=0;i<=200;++i)t.insert(imu(1+i*.005,Q::Identity(),V3::Zero(),V3(.4,0,0)));
    near(t.state().output().position,V3(.2,0,0),1e-8,"acceleration actively propagates position");
    near(t.state().output().velocity_body,V3(.4,0,0),1e-8,"acceleration actively propagates velocity");
    auto before=t.state().output();auto after=t.predicted(3.).output();
    require(after.velocity_body.x()>.3,"missing IMU does not silently zero real motion");
    require(after.pose_covariance.trace()>before.pose_covariance.trace(),"missing IMU grows uncertainty");
    auto historical=t.predicted(1.5).output();
    near(historical.position,V3(.05,0,0),1e-8,"prediction before a queued future sample uses historical state");
    require(std::abs(historical.time-1.5)<1e-12,"historical prediction keeps requested timestamp");
  }
  for(bool circle:{false,true}){
    auto events=walking(circle);DorabTimeline ordered,delayed;
    for(const auto& e:events)ordered.insert(e);
    V3 truth=circle?V3(std::sin(1.2),1-std::cos(1.2),0):V3(1.2,0,0);
    auto out=ordered.state().output();
    std::cout<<(circle?"Circle":"Straight")<<" synthetic endpoint error: "<<(out.position-truth).norm()<<" m\n";
    near(out.position,truth,.05,"walking endpoint error below five centimeters");
    near(out.velocity_body,V3(.2,0,0),.02,"walking body velocity");validCovariance(out);
    std::vector<std::pair<double,DorabEvent>> arrivals;
    for(const auto& e:events)arrivals.emplace_back(e.time+(e.kind==DorabEventKind::Lidar?.075:0.),e);
    std::stable_sort(arrivals.begin(),arrivals.end(),[](const auto& a,const auto& b){return a.first<b.first;});
    for(const auto& e:arrivals)delayed.insert(e.second);
    auto late=delayed.state().output();near(late.position,out.position,1e-10,"delayed lidar exact replay position");
    near(late.velocity_body,out.velocity_body,1e-10,"delayed lidar exact replay velocity");
    require((late.pose_covariance-out.pose_covariance).norm()<1e-10,"delayed lidar exact replay covariance");
    require(delayed.delayed>0,"late measurement path exercised");
  }
  {
    DorabTimeline t;
    for(int i=0;i<=1800;++i){double stamp=1+i*.005;t.insert(imu(stamp,Q::Identity(),V3(0,0,.025),V3(.12,-.08,.05)));
      if(i%4==0)t.insert(feet(stamp));
      if(i%10==0)t.insert(laser(stamp));
    }
    std::cout<<"Estimated biases: gyro="<<t.state().gyroBias().transpose()<<" accel="<<t.state().accelBias().transpose()<<"\n";
    near(t.state().gyroBias(),V3(0,0,.025),.01,"gyro bias estimated");
    near(t.state().accelBias(),V3(.12,-.08,.05),.04,"accelerometer bias estimated");
    near(t.state().output().position,V3::Zero(),.02,"biases do not cause stationary drift");validCovariance(t.state().output());
  }
  {
    DorabTimeline t;
    for(int i=0;i<=800;++i){double stamp=1+i*.005;t.insert(imu(stamp));
      if(i%10==0)t.insert(laser(stamp));
      if(i%4==0){auto e=feet(stamp);if(i>100)for(int j=0;j<4;++j)e.feet[j].position.x()+=.06*std::sin(10*(stamp-1.5)+j);t.insert(e);}
    }
    std::cout<<"Slip synthetic endpoint error: "<<t.state().output().position.norm()<<" m; rejected contacts="<<t.state().rejected_contacts<<"\n";
    require(t.state().rejected_contacts>0,"slipping contact conflicts detected");
    near(t.state().output().position,V3::Zero(),.1,"stationary lidar limits false leg displacement");validCovariance(t.state().output());
  }
  {
    DorabTimeline t;
    for(int i=0;i<=300;++i){double stamp=1+i*.005;Q q=Q::Identity();V3 w=V3::Zero();
      if(i>=100){double r=std::min(3.141592653589793,(i-100)*.005*6.283185307179586);q=Q(Eigen::AngleAxisd(r,V3::UnitX()));if(i<200)w=V3(6.283185307179586,0,0);}
      t.insert(imu(stamp,q,w));if(i%4==0)t.insert(feet(stamp,q,i<100?.8:0.));
    }
    require(t.state().supports()==0,"all four contact states removed on loss of support");
    require(t.state().output().orientation.toRotationMatrix()(2,2)<-.99,"orientation tracks a full overturn");validCovariance(t.state().output());
  }
  {
    DorabTimeline t;
    // An overconfident false stationary-contact solution must not reject a
    // repeatedly consistent external velocity forever.
    for(int i=0;i<=400;++i){double stamp=1+i*.005;t.insert(imu(stamp));if(i%4==0)t.insert(feet(stamp));}
    for(int i=0;i<3;++i)t.insert(laser(3.01+i*.05,Eigen::Vector2d(1.5,0)));
    require(t.state().lidar_recoveries>0,"consistent lidar can recover after innovation rejection");
    require(t.state().output().velocity_body.x()>.5,"lidar recovery corrects velocity rather than setting zero");validCovariance(t.state().output());
  }
  {
    DorabTimeline t;t.insert(imu(1.));t.insert(feet(1.));
    auto old=t.state().output();auto invalid=laser(1.01);invalid.velocity_covariance.setZero();bool caught=false;
    try{t.insert(invalid);}catch(...){caught=true;}
    require(caught,"singular lidar covariance rejected");near(t.state().output().position,old.position,1e-12,"rejected lidar leaves state intact");
    invalid=feet(1.01);invalid.feet[0].position.x()=NAN;caught=false;
    try{t.insert(invalid);}catch(...){caught=true;}
    require(caught,"invalid contact measurement rejected transactionally");
    require(t.insert(imu(1.01)),"history remains usable after bad lidar and contact data");
  }
  auto seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
  std::cout<<"InEKF checks passed: "<<checks<<"; native synthetic suite wall time: "<<seconds<<" s\n";
  return 0;
 }catch(const std::exception& e){std::cerr<<"InEKF check failed: "<<e.what()<<"\n";return 1;}}
