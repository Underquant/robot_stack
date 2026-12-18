#pragma once
// map→odom 的 SE(2) 误差状态卡尔曼滤波（纯头文件，无 ROS 依赖）。
//
// 设计依据：collected_logs/ESKF_map2odom_方案评估与改进.md
//   状态 X=(x,y,yaw) 表示 ^mapT_odom；误差 δ 定义在 odom 系（右扰动）。
//   名义值不随里程变化，只增长协方差 P ← P + Q·Δs（车不动 P 不增长）。
//   观测 z 来自 GICP 配准结果；R 由 Hessian 信息矩阵 / overlap / 内点数构造。
//   三级门限：χ²(3dof,99%) → 变化率(按米) → 序列确认(连续 N 次一致才接受台阶)。
//   输出独立整形器：斜率限制后的值与滤波器状态解耦，绝不反馈回滤波器。
//
// 线程约定：所有方法由调用方在同一 mutex 下调用（relocalization.cpp 已有 mutex_）。
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <ostream>

namespace rs_localization
{

class MapOdomESKF
{
public:
  struct Config
  {
    bool enabled = true;
    double sigma_q_xy = 0.001;             // m/m，平移过程噪声（按行驶距离）
    double sigma_q_yaw = 0.000174533;      // rad/m（0.01°/m），航向平移漂移
    double sigma_q_yaw_rot = 0.000349066;  // rad/rad（0.02°/rad），原地旋转漂移
    double sigma_r_x = 0.002;              // m，观测协方差下限
    double sigma_r_y = 0.005;
    double sigma_r_yaw = 0.000349066;      // rad（0.02°）
    double correlation_inflation = 2.0;    // GICP 以 odom 为初值 → R 膨胀
    double max_condition = 100.0;          // Hessian 条件数上限
    double mahalanobis_gate = 11.344866;   // χ²₃(99%)
    double rate_limit_xy = 0.05;           // m/s 输出斜率
    double rate_limit_yaw = 0.008726646;   // rad/s（0.5°/s）
    double confirm_count = 3.0;            // 序列确认所需连续观测次数
    double confirm_sigma = 5.0;            // 确认容差（×σ_r）
    double max_step_distance = 0.15;       // m，超过此值不确认，直接判为失配
    bool log_stats = false;
  };

  struct Observation
  {
    double x = 0.0, y = 0.0, yaw = 0.0;
    // 由 Hessian 变换得到的观测协方差（odom 系，3×3 = x,y,yaw），调用方填入。
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  };

  struct Stats
  {
    size_t accepted = 0, rejected = 0, confirmed = 0, rate_rejected = 0;
    double last_nis = 0.0;
  };

  MapOdomESKF()
  {
    resetCovariance();
  }

  explicit MapOdomESKF(const Config & cfg) : cfg_(cfg)
  {
    resetCovariance();
  }

  void configure(const Config & cfg)
  {
    cfg_ = cfg;
    resetCovariance();
  }

  bool enabled() const {return cfg_.enabled;}
  bool initialized() const {return initialized_;}
  const Stats & stats() const {return stats_;}

  // 首次初始化或人工重置（/initialpose、地图切换、时间回跳）。yaw 保持 unwrapped。
  void reset(double x, double y, double yaw)
  {
    x_ = x; y_ = y; yaw_ = yaw;
    out_x_ = x; out_y_ = y; out_yaw_ = yaw;
    initialized_ = true;
    pending_.reset();
    pending_count_ = 0;
    consecutive_rejections_ = 0;
    resetCovariance();
  }

  void invalidate()
  {
    initialized_ = false;
    pending_.reset();
    pending_count_ = 0;
    consecutive_rejections_ = 0;
    resetCovariance();
  }

  // 每个 odom tick 调用；名义值保持，P 按行驶距离增长。
  // ds / dyaw 为相对上一次 odom 的位移增量与航向增量（dyaw 应为 wrap 后值）。
  void predict(double ds, double dyaw)
  {
    if (!initialized_ || !cfg_.enabled) {
      return;
    }
    ds = std::max(0.0, ds);
    // 单 tick 异常大增量：里程计跳变，不累积协方差（由上层判定是否 reset）。
    if (ds > 1.0 || std::abs(dyaw) > 1.0) {
      return;
    }
    const double qxy = cfg_.sigma_q_xy * cfg_.sigma_q_xy * ds;
    const double qyaw = cfg_.sigma_q_yaw * cfg_.sigma_q_yaw * ds +
      cfg_.sigma_q_yaw_rot * cfg_.sigma_q_yaw_rot * std::abs(dyaw);
    P_(0, 0) += qxy;
    P_(1, 1) += qxy;
    P_(2, 2) += qyaw;
  }

  // GICP 成功时调用。返回 true 表示观测被接受（含序列确认的台阶）。
  bool update(const Observation & obs)
  {
    if (!cfg_.enabled) {
      if (!initialized_) {
        reset(obs.x, obs.y, obs.yaw);
      }
      return true;
    }
    if (!initialized_) {
      reset(obs.x, obs.y, obs.yaw);
      return true;
    }
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    const double dx = obs.x - x_, dy = obs.y - y_;
    // 右扰动新息：e = R(yaw)^T (p_z - p_x)
    Eigen::Vector3d e(c * dx + s * dy, -s * dx + c * dy, wrap(obs.yaw - yaw_));

    Eigen::Matrix3d R = obs.R;
    sanitizeCovariance(R);
    Eigen::Matrix3d S = P_ + R;
    const double nis = static_cast<double>(e.transpose() * S.inverse() * e);
    stats_.last_nis = nis;

    // L1 硬门限：χ²₃(99%)
    if (nis > cfg_.mahalanobis_gate) {
      return handleOutlier(obs, e, nis);
    }
    pending_.reset();
    pending_count_ = 0;
    consecutive_rejections_ = 0;
    return applyUpdate(e, S, R);
  }

  // 输出整形：每次 odom tick 调用，dt 为墙钟秒数。返回限斜率后的位姿。
  Observation shape(double dt)
  {
    if (!initialized_ || !cfg_.enabled) {
      return {x_, y_, yaw_, Eigen::Matrix3d::Identity()};
    }
    dt = std::clamp(dt, 0.0, 0.5);
    const double lim_xy = cfg_.rate_limit_xy * dt;
    const double lim_yaw = cfg_.rate_limit_yaw * dt;
    out_x_ += std::clamp(x_ - out_x_, -lim_xy, lim_xy);
    out_y_ += std::clamp(y_ - out_y_, -lim_xy, lim_xy);
    out_yaw_ += std::clamp(wrap(yaw_ - out_yaw_), -lim_yaw, lim_yaw);
    return {out_x_, out_y_, out_yaw_, Eigen::Matrix3d::Identity()};
  }

  // 当前输出（未推进整形器），供配准回调直接构造 TF。
  Observation output() const {return {out_x_, out_y_, out_yaw_, Eigen::Matrix3d::Identity()};}
  Observation state() const {return {x_, y_, yaw_, Eigen::Matrix3d::Identity()};}

  size_t consecutiveRejections() const {return consecutive_rejections_;}
  bool suspect() const {return consecutive_rejections_ >= 3;}
  double covarianceXX() const {return P_(0, 0);}

  // 把 GICP 的 6×6 信息矩阵转成 odom 系 3×3 观测协方差。
  // H 的索引：0,1,2 = tx,ty,tz；3,4,5 = rx,ry,rz。
  // GICP 在 map 系估计，map→odom 误差在 odom 系 → C_odom = R(yaw)^T · C_map · R(yaw)。
  static Eigen::Matrix3d covarianceFromInformation(
    const Eigen::Matrix<double, 6, 6> & H, double map_yaw, const Config & cfg)
  {
    Eigen::Matrix3d H3 = Eigen::Matrix3d::Zero();
    const int idx[3] = {0, 1, 5};
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        H3(i, j) = H(idx[i], idx[j]);
      }
    }
    // 条件数约束 + 对角加载，避免通道内 Hessian 病态求逆爆炸。
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(H3);
    if (es.info() != Eigen::Success) {
      return Eigen::Vector3d(cfg.sigma_r_x, cfg.sigma_r_y, cfg.sigma_r_yaw).array().square().matrix().asDiagonal();
    }
    Eigen::Vector3d lam = es.eigenvalues().cwiseMax(1e-6);
    const double lmax = lam.maxCoeff();
    lam = lam.cwiseMax(lmax / std::max(1.0, cfg.max_condition));
    Eigen::Matrix3d C = es.eigenvectors() * lam.asDiagonal() * es.eigenvectors().transpose();
    C = C.inverse().eval();

    const double c = std::cos(map_yaw), s = std::sin(map_yaw);
    Eigen::Matrix3d Ad;   // R(yaw)^T 作用于 xy，yaw 分量不变
    Ad << c, s, 0,
          -s, c, 0,
          0, 0, 1;
    C = Ad * C * Ad.transpose();

    // 观测质量与相关性膨胀。
    C *= cfg.correlation_inflation * cfg.correlation_inflation;
    C(0, 0) += cfg.sigma_r_x * cfg.sigma_r_x;
    C(1, 1) += cfg.sigma_r_y * cfg.sigma_r_y;
    C(2, 2) += cfg.sigma_r_yaw * cfg.sigma_r_yaw;
    return C;
  }

  // 匹配质量系数：overlap 越低 / 内点越少，R 越大（乘在协方差上，即标准差乘 sqrt）。
  static Eigen::Matrix3d inflateByQuality(
    const Eigen::Matrix3d & C, double overlap, double min_overlap, size_t inliers, size_t min_inliers)
  {
    const double ov = std::clamp((overlap - min_overlap) / std::max(1e-6, 1.0 - min_overlap), 0.0, 1.0);
    const double inl = std::clamp(static_cast<double>(inliers) / std::max<size_t>(1, min_inliers), 0.0, 1.0);
    const double k = 1.0 + 2.0 * (1.0 - ov) + (1.0 - inl);
    return C * k;
  }

  static double wrap(double a)
  {
    constexpr double pi = 3.14159265358979323846;
    double r = std::fmod(a + pi, 2 * pi);
    if (r < 0) {r += 2 * pi;}
    return r - pi;
  }

private:
  void resetP()
  {
    P_ = Eigen::Matrix3d::Zero();
    P_(0, 0) = std::pow(2 * cfg_.sigma_r_x, 2);
    P_(1, 1) = std::pow(2 * cfg_.sigma_r_y, 2);
    P_(2, 2) = std::pow(2 * cfg_.sigma_r_yaw, 2);
  }

  void resetCovariance()
  {
    resetP();
    P_(0, 0) = std::pow(2 * cfg_.sigma_r_x, 2);
    P_(1, 1) = std::pow(2 * cfg_.sigma_r_y, 2);
    P_(2, 2) = std::pow(2 * cfg_.sigma_r_yaw, 2);
    stats_ = Stats{};
  }

  void sanitizeCovariance(Eigen::Matrix3d & R) const
  {
    for (int i = 0; i < 3; ++i) {
      if (!std::isfinite(R(i, i)) || R(i, i) <= 0.0) {
        R.setIdentity();
        R(0, 0) = cfg_.sigma_r_x * cfg_.sigma_r_x;
        R(1, 1) = cfg_.sigma_r_y * cfg_.sigma_r_y;
        R(2, 2) = cfg_.sigma_r_yaw * cfg_.sigma_r_yaw;
        break;
      }
    }
    R = 0.5 * (R + R.transpose()).eval();
  }

  bool applyUpdate(const Eigen::Vector3d & e, const Eigen::Matrix3d & S0, Eigen::Matrix3d R)
  {
    Eigen::Matrix3d S = S0;
    // Huber IRLS：对中等新息降权，不直接丢弃（c=2.0，2 次迭代）。
    Eigen::Vector3d sig = S.diagonal().cwiseSqrt();
    for (int it = 0; it < 2; ++it) {
      const Eigen::Vector3d w = (2.0 * sig.array() / e.array().abs().cwiseMax(1e-9)).matrix().cwiseMin(1.0);
      Eigen::Matrix3d r_eff = R.array() / (w * w.transpose()).array();
      S = P_ + r_eff;
    }
    const Eigen::Matrix3d K = P_ * S.inverse();
    const Eigen::Vector3d corr = K * e;
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    x_ += c * corr[0] - s * corr[1];
    y_ += s * corr[0] + c * corr[1];
    yaw_ += corr[2];   // unwrapped：绝不 wrap，否则 yaw≈±180° 时制造假 360° 跳变
    const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    P_ = ((I - K) * P_ * (I - K).transpose() + K * R * K.transpose()).eval();  // Joseph
    ++stats_.accepted;
    return true;
  }

  bool handleOutlier(const Observation & obs, const Eigen::Vector3d & e, double nis)
  {
    (void)e;
    // L2 变化率门限（按米）：单帧巨大偏差直接判失配，不进入确认流程。
    const Eigen::Vector3d step(obs.x - x_, obs.y - y_, wrap(obs.yaw - yaw_));
    const double step_xy = std::hypot(step[0], step[1]);
    if (step_xy > cfg_.max_step_distance) {
      ++stats_.rate_rejected;
      ++consecutive_rejections_;
      ++stats_.rejected;
      return false;
    }

    // L3 序列确认：连续 N 次一致的候选才接受真实台阶（重配准/地图修正）。
    if (!pending_) {
      pending_ = Eigen::Vector3d(obs.x, obs.y, obs.yaw);
      pending_count_ = 1;
    } else {
      const Eigen::Vector3d d(obs.x - pending_->x(), obs.y - pending_->y(), wrap(obs.yaw - pending_->z()));
      Eigen::Vector3d tol(cfg_.confirm_sigma * cfg_.sigma_r_x,
                          cfg_.confirm_sigma * cfg_.sigma_r_y,
                          cfg_.confirm_sigma * cfg_.sigma_r_yaw);
      if ((d.array().abs() <= tol.array()).all()) {
        ++pending_count_;
      } else {
        pending_ = Eigen::Vector3d(obs.x, obs.y, obs.yaw);
        pending_count_ = 1;
      }
    }
    (void)nis;
    if (pending_count_ >= static_cast<size_t>(cfg_.confirm_count)) {
      x_ = pending_->x();
      y_ = pending_->y();
      yaw_ = pending_->z();
      resetP();   // 台阶确认后重置协方差，但保留累计统计（不调用 resetCovariance）
      pending_.reset();
      pending_count_ = 0;
      consecutive_rejections_ = 0;
      ++stats_.confirmed;
      return true;
    }
    ++stats_.rejected;
    ++consecutive_rejections_;
    return false;
  }

  Config cfg_;
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  double out_x_ = 0.0, out_y_ = 0.0, out_yaw_ = 0.0;
  Eigen::Matrix3d P_ = Eigen::Matrix3d::Zero();
  bool initialized_ = false;
  std::optional<Eigen::Vector3d> pending_;
  size_t pending_count_ = 0;
  size_t consecutive_rejections_ = 0;
  Stats stats_;
};

}  // namespace rs_localization
