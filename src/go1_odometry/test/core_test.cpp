// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/core.hpp"
#include <iostream>
#include <limits>
using namespace go1_odom;
int checks=0;
void require(bool b,const char* message){++checks;if(!b)throw std::runtime_error(message);}
int main(){try{
 Geometry g;Eigen::Matrix<double,12,1> q;for(int l=0;l<4;++l)q.segment<3>(3*l)=V3(0,.85,-1.7);
 for(int l=0;l<4;++l){V3 angles=q.segment<3>(3*l);auto f=foot(g,l,angles);
  require(std::abs(f.position.x()-g.hips[l].x())<1e-10,"symmetric standing x");
  for(int j=0;j<3;++j){auto plus=angles,minus=angles;plus[j]+=1e-6;minus[j]-=1e-6;
   V3 fd=(foot(g,l,plus).position-foot(g,l,minus).position)/2e-6;
   require((fd-f.jacobian.col(j)).norm()<1e-7,"analytic Jacobian");}}
 std::vector<std::string> names;std::vector<double> pos,vel;
 for(int i=11;i>=0;--i){names.push_back(std::string(legs[i/3])+"_"+joints[i%3]+"_joint");pos.push_back(q[i]);vel.push_back(0);}
 auto js=jointSample(1,names,pos,vel);require(bool(js),"permuted joints accepted");require((js->q-q).norm()<1e-10,"joint order mapping");
 auto bad=names;bad[0]="unknown";require(!jointSample(1,bad,pos,vel),"missing joint rejected");
 auto nanpos=pos;nanpos[0]=std::numeric_limits<double>::quiet_NaN();require(!jointSample(1,names,nanpos,vel),"NaN used field rejected");
 auto empty=vel;empty.clear();require(!jointSample(1,names,pos,empty),"missing velocities rejected");
 auto duplicate=names;duplicate.push_back(names[0]);auto p2=pos,v2=vel;p2.push_back(pos[0]);v2.push_back(vel[0]);
 require(!jointSample(1,duplicate,p2,v2),"duplicate joint rejected");
 ImuSample im{1,Q::Identity(),V3::Zero()};std::array<bool,4> supports{true,true,true,true};
 auto still=estimateLegs(g,*js,im,supports);require(bool(still)&&still->velocity.norm()<1e-10,"stationary velocity");
 require(still->height>.25&&still->height<.35,"standing height");
 supports.fill(false);require(!estimateLegs(g,*js,im,supports),"airborne feet excluded");supports.fill(true);
 V3 expected(.12,-.03,.01),omega(.01,-.02,.1);im.omega=omega;
 for(int l=0;l<4;++l){auto f=foot(g,l,q.segment<3>(3*l));js->dq.segment<3>(3*l)=f.jacobian.fullPivLu().solve(-expected-omega.cross(f.position));}
 auto moving=estimateLegs(g,*js,im,supports);require(bool(moving)&&(moving->velocity-expected).norm()<1e-9,"translation with rotation compensation");
 auto f=foot(g,0,q.segment<3>(0));js->dq.segment<3>(0)=f.jacobian.fullPivLu().solve(-V3(.7,0,0)-omega.cross(f.position));
 moving=estimateLegs(g,*js,im,supports);require(bool(moving)&&moving->supports==3&&(moving->velocity-expected).norm()<1e-9,"slipping outlier rejected");
 ContactGate gate;require(!gate.update(1,10).active,"contact debounce starts");require(gate.update(1.03,10).active,"contact enters");
 require(gate.update(1.04,0).active,"contact off debounce");require(!gate.update(1.07,0).active,"contact exits");
 require(!gate.update(.1,0).active,"contact clock reset");
 std::vector<V3> repeated(9,V3(3,0,4));require(std::abs(contactEvidence(repeated)-5)<1e-10,"duplicate forces not summed");
 History<ImuSample> history;require(history.add(im),"history insert");require(!history.add(im),"duplicate timestamp ignored");
 require(history.nearest(1.02,.04)!=nullptr,"nearest sample");require(history.nearest(1.2,.04)==nullptr,"stale sample rejected");
 require(history.atOrBefore(.99,.04)==nullptr,"future contact not used");
 require(history.atOrBefore(1.01,.04)!=nullptr,"past contact selected");
 require(!validQuaternion(Q(0,0,0,0)),"zero quaternion rejected");require(validQuaternion(Q::Identity()),"unit quaternion accepted");
 History<JointSample> joint_history;JointSample a;a.time=2.;a.q=q;a.dq.setConstant(.5);
 joint_history.add(a);require(!positionVelocity(joint_history),"derivative waits for history");
 auto b=a;b.time=2.03;joint_history.add(b);
 auto derivative=positionVelocity(joint_history);
 require(bool(derivative)&&derivative->sample.dq.norm()<1e-10,"static positions override biased reported velocities");
 require(std::abs(derivative->reported_error_rps-.5)<1e-10,"reported velocity discrepancy measured");
 auto static_legs=estimateLegs(g,derivative->sample,ImuSample{2.03,Q::Identity(),V3::Zero()},supports);
 require(bool(static_legs)&&static_legs->velocity.norm()<1e-10,"biased dq cannot create standing leg velocity");
 History<JointSample> linear;linear.add(a);b.time=2.04;b.q=q+Eigen::Matrix<double,12,1>::Constant(.01);linear.add(b);
 derivative=positionVelocity(linear);
 require(bool(derivative)&&(derivative->sample.dq-Eigen::Matrix<double,12,1>::Constant(.25)).norm()<1e-9,"timestamped nonzero position derivative");
 History<JointSample> gap;gap.add(a);b.time=2.2;gap.add(b);
 require(!positionVelocity(gap),"large joint sampling gap rejected");
 History<ContactSample> support_history;support_history.add({2.,true,10});support_history.add({2.02,true,10});support_history.add({2.04,true,10});
 require(continuousSupport(support_history,2.01,2.04,.04),"stable support accepted over derivative interval");
 support_history.add({2.05,false,0});support_history.add({2.06,true,10});
 require(!continuousSupport(support_history,2.04,2.06,.04),"transient lost support invalidates derivative interval");
 require(!continuousSupport(support_history,1.9,2.04,.04),"unknown support before interval rejected");
 require(!continuousSupport(support_history,2.04,2.2,.04),"stale support after interval rejected");
 History<ContactSample> support_gap;support_gap.add({2.,true,10});support_gap.add({2.1,true,10});
 require(!continuousSupport(support_gap,2.,2.1,.04),"contact gap inside interval rejected");
 std::cout<<checks<<" core assertions passed\n";return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}
