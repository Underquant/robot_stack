#pragma once

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace rs_localization
{
inline geometry_msgs::msg::TransformStamped stamped_transform(
  const Eigen::Isometry3d & transform, const rclcpp::Time & stamp,
  const std::string & parent, const std::string & child)
{
  auto message = tf2::eigenToTransform(transform);
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  return message;
}
}  // namespace rs_localization
