#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rs_localization
{
class RobotPath
{
public:
  explicit RobotPath(rclcpp::Node & node)
  : publisher_(node.create_publisher<nav_msgs::msg::Path>(
      "robot_path", rclcpp::QoS(1).reliable().transient_local()))
  {
    path_.poses.reserve(max_poses_);
  }

  void append(const geometry_msgs::msg::PoseStamped & pose)
  {
    if (!path_.poses.empty()) {
      const auto dt = rclcpp::Time(pose.header.stamp) - rclcpp::Time(path_.header.stamp);
      if (dt.nanoseconds() < 0 || pose.header.frame_id != path_.header.frame_id) {
        path_.poses.clear();
      } else if (dt.nanoseconds() < sample_period_ns_) {
        return;
      }
    }
    if (path_.poses.size() == max_poses_) {
      path_.poses.erase(path_.poses.begin());
    }
    path_.header = pose.header;
    path_.poses.push_back(pose);
    publisher_->publish(path_);
  }

  void reset()
  {
    if (!path_.poses.empty()) {
      path_.poses.clear();
      publisher_->publish(path_);
    }
  }

private:
  static constexpr size_t max_poses_ = 3000;
  static constexpr int64_t sample_period_ns_ = 200'000'000;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
  nav_msgs::msg::Path path_;
};
}  // namespace rs_localization
