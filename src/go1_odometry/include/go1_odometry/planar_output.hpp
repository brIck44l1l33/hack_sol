// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cmath>

namespace go1_odom {
// Output-only component projection. Does not mutate the filter or input message.
// All fields except the explicitly suppressed components remain untouched.
template<class Odometry>
bool projectPlanarOutput(Odometry& m,bool enabled,double z){
  if(!enabled)return true;
  const auto& input=m.pose.pose.orientation;
  double x=input.x,y=input.y,qz=input.z,w=input.w;
  double norm2=x*x+y*y+qz*qz+w*w;
  if(!std::isfinite(z)||!std::isfinite(norm2)||norm2<1e-12)return false;
  double heading=std::atan2(2.*(w*qz+x*y),norm2-2.*(y*y+qz*qz));
  m.pose.pose.position.z=z;
  auto& q=m.pose.pose.orientation;
  q.x=0.;q.y=0.;q.z=std::sin(heading/2.);q.w=std::cos(heading/2.);
  m.twist.twist.linear.z=0.;
  m.twist.twist.angular.x=0.;m.twist.twist.angular.y=0.;
  return true;
}

// TF is formed exclusively from the final published Odometry, never raw input.
template<class Odometry,class Transform>
void odometryTransform(const Odometry& m,Transform& transform){
  transform.header=m.header;transform.child_frame_id=m.child_frame_id;
  transform.transform.translation.x=m.pose.pose.position.x;
  transform.transform.translation.y=m.pose.pose.position.y;
  transform.transform.translation.z=m.pose.pose.position.z;
  transform.transform.rotation=m.pose.pose.orientation;
}
} // namespace go1_odom
