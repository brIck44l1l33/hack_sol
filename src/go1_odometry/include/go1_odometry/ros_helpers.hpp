// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "go1_odometry/core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/create_timer.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <iostream>
namespace go1_odom {
inline double seconds(const builtin_interfaces::msg::Time& t){return double(t.sec)+double(t.nanosec)*1e-9;}
inline Q quaternion(const geometry_msgs::msg::Quaternion& q){return Q(q.w,q.x,q.y,q.z);}
inline geometry_msgs::msg::Quaternion message(const Q& input){auto q=input.normalized();geometry_msgs::msg::Quaternion m;m.x=q.x();m.y=q.y();m.z=q.z();m.w=q.w();return m;}
inline V3 vector(const geometry_msgs::msg::Vector3& v){return {v.x,v.y,v.z};}
inline bool fresh(double now,double stamp,double limit=.15){return stamp>0 && now-stamp>=-.03 && now-stamp<=limit;}
inline void diag(rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub,
 const rclcpp::Time& stamp,const std::string& name,int level,const std::string& text){
 diagnostic_msgs::msg::DiagnosticArray a;a.header.stamp=stamp;
 diagnostic_msgs::msg::DiagnosticStatus s;s.name=name;s.hardware_id="go1_t4";s.level=level;s.message=text;a.status.push_back(s);pub->publish(a);
}
inline Eigen::Isometry3d transform(tf2_ros::Buffer& buffer,const std::string& parent,const std::string& child) {
 auto t=buffer.lookupTransform(parent,child,tf2::TimePointZero);
 Q q=quaternion(t.transform.rotation);if(!validQuaternion(q))throw std::runtime_error("invalid TF quaternion");
 Eigen::Isometry3d T=Eigen::Isometry3d::Identity();T.linear()=q.normalized().toRotationMatrix();
 T.translation()=vector(t.transform.translation);return T;
}
} // namespace
