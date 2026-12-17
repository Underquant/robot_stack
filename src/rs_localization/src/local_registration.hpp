#pragma once
// 重定位调度组件
//   RegistrationScheduler  按距离 / 角度 / 时间触发配准，失败快速重试，并限制最高频率
//   配准统一使用整张先验地图 + 6 自由度 GICP（无局部子图、无平面约束）
#include <cmath>
#include <memory>
#include <Eigen/Geometry>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/factors/general_factor.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/registration/registration_helper.hpp>

namespace rs_localization
{

struct SchedulerParams
{
  double min_interval = 0.5;   // 两次配准最短间隔 s（频率上限）
  double max_interval = 3.0;   // 静止时最长间隔 s
  double distance = 0.8;       // 走过此距离触发 m
  double angle = 0.35;         // 转过此角度触发 rad
  double retry = 0.5;          // 失败后重试间隔 s
};

class RegistrationScheduler
{
public:
  explicit RegistrationScheduler(const SchedulerParams & p = SchedulerParams()) : p_(p) {}

  void reset()
  {
    has_last_ = false;
    retry_ = false;
    next_allowed_ = 0.0;
  }

  bool due(double t, const Eigen::Isometry3d & odom_from_base) const
  {
    if (t < next_allowed_) {
      return false;
    }
    if (!has_last_ || retry_) {
      return true;
    }
    const double dist = (odom_from_base.translation() - last_.translation()).head<2>().norm();
    const Eigen::Matrix3d dR = last_.linear().transpose() * odom_from_base.linear();
    const double dyaw = std::abs(std::atan2(dR(1, 0), dR(0, 0)));
    return t - last_t_ >= p_.max_interval || dist >= p_.distance || dyaw >= p_.angle;
  }

  void success(double t, const Eigen::Isometry3d & odom_from_base)
  {
    has_last_ = true;
    retry_ = false;
    last_t_ = t;
    last_ = odom_from_base;
    next_allowed_ = t + p_.min_interval;
  }

  void failure(double t)
  {
    retry_ = true;
    next_allowed_ = t + p_.retry;
  }

  const SchedulerParams & params() const {return p_;}

private:
  SchedulerParams p_;
  bool has_last_ = false, retry_ = false;
  double last_t_ = 0.0, next_allowed_ = 0.0;
  Eigen::Isometry3d last_ = Eigen::Isometry3d::Identity();
};

// 6 自由度 GICP：源点云在 odom 系、结果为 map←odom；不做平面约束，rx/ry/tz 全部参与优化。
inline small_gicp::RegistrationResult align_gicp(
  const small_gicp::PointCloud & target, const small_gicp::KdTree<small_gicp::PointCloud> & tree,
  const small_gicp::PointCloud & source, const Eigen::Isometry3d & init,
  const small_gicp::RegistrationSetting & s)
{
  return small_gicp::align(target, source, tree, init, s);
}

}  // namespace rs_localization
