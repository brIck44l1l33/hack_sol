// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/planar_output.hpp"
#include <array>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <limits>
struct V{double x=0,y=0,z=0;};
struct Q{double x=0,y=0,z=0,w=1;};
struct Header{int sec=1,nanosec=234;std::string frame_id="odom";};
struct Pose{V position;Q orientation;};
struct Twist{V linear,angular;};
struct PoseCov{Pose pose;std::array<double,36> covariance{};};
struct TwistCov{Twist twist;std::array<double,36> covariance{};};
struct Odom{Header header;std::string child_frame_id="trunk";PoseCov pose;TwistCov twist;};
struct TransformValue{V translation;Q rotation;};
struct Transform{Header header;std::string child_frame_id;TransformValue transform;};
static int checks=0;
void check(bool ok,const char* text){++checks;if(!ok)throw std::runtime_error(text);}
void near(double a,double b,const char* text){check(std::abs(a-b)<1e-11,text);}
Q euler(double r,double p,double y){
 double cr=std::cos(r/2),sr=std::sin(r/2),cp=std::cos(p/2),sp=std::sin(p/2),cy=std::cos(y/2),sy=std::sin(y/2);
 return {sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy};
}
double heading(const Q&q){return std::atan2(2*(q.w*q.z+q.x*q.y),q.w*q.w+q.x*q.x-q.y*q.y-q.z*q.z);}
std::string fingerprint(const Odom&m){
 std::ostringstream s;s<<std::hexfloat<<m.header.sec<<' '<<m.header.nanosec<<' '<<m.header.frame_id<<' '<<m.child_frame_id;
 const auto&p=m.pose.pose;const auto&t=m.twist.twist;
 for(double v:{p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w,
               t.linear.x,t.linear.y,t.linear.z,t.angular.x,t.angular.y,t.angular.z})s<<' '<<v;
 for(auto v:m.pose.covariance)s<<' '<<v;
 for(auto v:m.twist.covariance)s<<' '<<v;
 return s.str();
}
int main(){try{
 for(double roll:{-.4,.2})for(double pitch:{-.3,.5})for(double yaw:{-3.13,-1.,0.,1.,3.13})for(double z:{-131.58,0.,2.}){
  Odom raw;raw.pose.pose.position={1.25,-2.75,z};raw.pose.pose.orientation=euler(roll,pitch,yaw);
  raw.twist.twist.linear={.3,-.2,-6.};raw.twist.twist.angular={.1,-.3,.4};
  for(int i=0;i<36;++i){raw.pose.covariance[i]=.01*(i+1);raw.twist.covariance[i]=.02*(i+1);}
  auto before=fingerprint(raw);auto m=raw;
  check(go1_odom::projectPlanarOutput(m,true,0.),"projection accepted");
  near(m.pose.pose.position.x,raw.pose.pose.position.x,"X unchanged");near(m.pose.pose.position.y,raw.pose.pose.position.y,"Y unchanged");
  near(m.pose.pose.position.z,0.,"Z fixed");near(m.pose.pose.orientation.x,0.,"roll removed");near(m.pose.pose.orientation.y,0.,"pitch removed");
  near(std::remainder(heading(m.pose.pose.orientation)-yaw,2*std::acos(-1.)),0.,"yaw retained");
  near(m.twist.twist.linear.z,0.,"vz removed");near(m.twist.twist.angular.x,0.,"wx removed");near(m.twist.twist.angular.y,0.,"wy removed");
  near(m.twist.twist.linear.x,.3,"vx unchanged");near(m.twist.twist.linear.y,-.2,"vy unchanged");near(m.twist.twist.angular.z,.4,"wz unchanged");
  check(m.pose.covariance==raw.pose.covariance&&m.twist.covariance==raw.twist.covariance,"covariance unchanged");
  check(m.header.sec==raw.header.sec&&m.header.nanosec==raw.header.nanosec&&m.header.frame_id=="odom"&&m.child_frame_id=="trunk","headers unchanged");
  Transform tf;go1_odom::odometryTransform(m,tf);
  check(tf.header.sec==m.header.sec&&tf.header.nanosec==m.header.nanosec&&tf.header.frame_id==m.header.frame_id&&tf.child_frame_id==m.child_frame_id,"TF header identical");
  check(tf.transform.translation.x==m.pose.pose.position.x&&tf.transform.translation.y==m.pose.pose.position.y&&tf.transform.translation.z==m.pose.pose.position.z,"TF position identical");
  check(tf.transform.rotation.x==m.pose.pose.orientation.x&&tf.transform.rotation.y==m.pose.pose.orientation.y&&tf.transform.rotation.z==m.pose.pose.orientation.z&&tf.transform.rotation.w==m.pose.pose.orientation.w,"TF orientation identical");
  check(fingerprint(raw)==before,"raw filter message untouched");
  auto three=raw;check(go1_odom::projectPlanarOutput(three,false,0.),"T4 accepted");check(fingerprint(three)==before,"T4 remains fully 3D");
 }
 for(int i=0;i<20000;++i){
  Odom raw;raw.pose.pose.position={i*.001,std::sin(i*.001),-i*.01};raw.pose.pose.orientation=euler(.2*std::sin(i*.001),.15,.001*i);
  Odom m=raw;check(go1_odom::projectPlanarOutput(m,true,.02),"long series accepted");
  check(m.pose.pose.position.x==raw.pose.pose.position.x&&m.pose.pose.position.y==raw.pose.pose.position.y,"long XY unchanged");
  near(m.pose.pose.position.z,.02,"long Z constant");near(std::remainder(heading(m.pose.pose.orientation)-heading(raw.pose.pose.orientation),2*std::acos(-1.)),0.,"long yaw unchanged");
  Transform tf;go1_odom::odometryTransform(m,tf);near(tf.transform.translation.z,.02,"long TF constant");
  // Nominal mounting offsets remain at their initial height above the floor.
  double floor_in_odom=-.32+.02;
  for(double mount_z:{.10,.08,-.12})near(tf.transform.translation.z+mount_z-floor_in_odom,.32+mount_z,"sensor nominal floor height preserved");
 }
 Odom m;auto before=fingerprint(m);check(!go1_odom::projectPlanarOutput(m,true,std::numeric_limits<double>::quiet_NaN()),"reject invalid Z");check(fingerprint(m)==before,"invalid parameter leaves output alone");
 m.pose.pose.orientation={0,0,0,0};check(!go1_odom::projectPlanarOutput(m,true,0.),"reject invalid quaternion");
 std::cout<<"PASS: "<<checks<<" checks; planar projection, TF identity, T4 passthrough, 20000-sample drift, nominal sensor heights\n";
 return 0;
}catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}}
