#pragma once

#include <cmath>

#include "av_core/se2.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

namespace av_state_estimation
{

inline geometry_msgs::msg::Quaternion yawToQuat(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

inline double quatToYaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

inline av_core::Pose2 toPose2(const geometry_msgs::msg::Pose & p)
{
  return av_core::Pose2{p.position.x, p.position.y, quatToYaw(p.orientation)};
}

inline void fillPose(const av_core::Pose2 & in, geometry_msgs::msg::Pose & out)
{
  out.position.x = in.x;
  out.position.y = in.y;
  out.position.z = 0.0;
  out.orientation = yawToQuat(in.yaw);
}

inline void fillTransform(const av_core::Pose2 & in, geometry_msgs::msg::TransformStamped & tf)
{
  tf.transform.translation.x = in.x;
  tf.transform.translation.y = in.y;
  tf.transform.translation.z = 0.0;
  tf.transform.rotation = yawToQuat(in.yaw);
}

}  // namespace av_state_estimation
