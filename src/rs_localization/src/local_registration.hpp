#pragma once
// 低占用率重定位组件（方案 2 + 方案 3）
//   RegistrationScheduler  按距离 / 角度 / 时间触发配准（方案 3），失败快速重试，并限制最高频率
//   LocalSubmap            先验地图按机器人位置裁出的局部子图，带 KD 树缓存，移动超过 refresh 才重建（方案 3）
//   align_gicp             small_gicp GICP；planar=true 时只优化 x / y / yaw（方案 2：平地 4 自由度）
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

class LocalSubmap
{
public:
  using Cloud = small_gicp::PointCloud;
  using Tree = small_gicp::KdTree<Cloud>;

  LocalSubmap(std::shared_ptr<const Cloud> map, double radius, double refresh, int threads, size_t min_points)
  : map_(std::move(map)), radius_(radius), refresh_(refresh), threads_(threads), min_points_(min_points) {}

  // 以 center（map 系）为中心更新子图；返回是否重建。子图点太少时退回整张地图。
  bool update(const Eigen::Vector3d & center)
  {
    if (cloud_ && (center - center_).head<2>().norm() < refresh_) {
      return false;
    }
    auto sub = std::make_shared<Cloud>();
    const double r2 = radius_ * radius_;
    const bool has_covs = map_->covs.size() == map_->points.size();
    for (size_t i = 0; i < map_->points.size(); ++i) {
      if ((map_->points[i].head<2>() - center.head<2>()).squaredNorm() < r2) {
        sub->points.push_back(map_->points[i]);
        if (has_covs) {
          sub->covs.push_back(map_->covs[i]);
        }
      }
    }
    if (sub->size() < min_points_) {
      sub = std::make_shared<Cloud>(*map_);
    }
    cloud_ = sub;
    tree_ = std::make_shared<Tree>(cloud_, small_gicp::KdTreeBuilderOMP(threads_));
    center_ = center;
    return true;
  }

  bool ready() const {return cloud_ != nullptr;}
  const Cloud & cloud() const {return *cloud_;}
  const Tree & tree() const {return *tree_;}
  double radius() const {return radius_;}
  void invalidate() {cloud_.reset(); tree_.reset();}

private:
  std::shared_ptr<const Cloud> map_;
  std::shared_ptr<Cloud> cloud_;
  std::shared_ptr<Tree> tree_;
  Eigen::Vector3d center_ = Eigen::Vector3d::Zero();
  double radius_, refresh_;
  int threads_;
  size_t min_points_;
};

// planar=true：在 init 的局部坐标下只放开 yaw、x、y（RestrictDoFFactor 软约束，rx/ry/tz 锁定）。
// 源点云在 odom 系、结果为 map←odom；odom 的 z 轴即启动时的重力方向，平地上等效 2D 匹配。
inline small_gicp::RegistrationResult align_gicp(
  const small_gicp::PointCloud & target, const small_gicp::KdTree<small_gicp::PointCloud> & tree,
  const small_gicp::PointCloud & source, const Eigen::Isometry3d & init,
  const small_gicp::RegistrationSetting & s, bool planar)
{
  if (!planar) {
    return small_gicp::align(target, source, tree, init, s);
  }
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP,
    small_gicp::RestrictDoFFactor> reg;
  reg.reduction.num_threads = s.num_threads;
  reg.rejector.max_dist_sq = s.max_correspondence_distance * s.max_correspondence_distance;
  reg.criteria.rotation_eps = s.rotation_eps;
  reg.criteria.translation_eps = s.translation_eps;
  reg.optimizer.max_iterations = s.max_iterations;
  reg.general_factor.set_rotation_mask(Eigen::Array3d(0.0, 0.0, 1.0));
  reg.general_factor.set_translation_mask(Eigen::Array3d(1.0, 1.0, 0.0));
  return reg.align(target, source, tree, init);
}

}  // namespace rs_localization
