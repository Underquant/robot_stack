// LiDAR 倾斜矫正节点 — IMU 俯仰/横滚补偿（Livox Mid360 CustomMsg）
//
// 由 boustrophedon_navigation/lidar_tilt_correction.py 原样移植为 C++。
// 移植动机：Python 版每帧 244 ms 中 138 ms（57%）花在 rclpy 对 CustomMsg 的
// 反序列化上（每点在 C 层新建一个 PyObject），Python 层任何改写都碰不到这块开销，
// 9 Hz 的点云被硬闸成 4.5 Hz、常驻 110% CPU。C++ 里 points 是 std::vector，
// 反序列化开销降到亚毫秒级。
//
// 语义与 Python 版逐行对齐（参数默认值、三模式分支、EMA 滤波、时间对齐、
// 诊断日志格式全部保持一致），topic 名与类型不变（CustomMsg 进 / CustomMsg 出），
// 因此下游 fast_lio / lightning 零改动：
//
//   livox/imu   (sensor_msgs/Imu)              ──┐
//                                                ├──→ lidar_tilt_correction ──→ /cloud_tilt_corrected
//   livox/lidar (livox_ros_driver2/CustomMsg)  ──┘
//
// 坐标变换（只补偿俯仰，研磨机横滚 ≈ 0）：
//   设 IMU 实时俯仰角为 p，对点 (x_l, y_l, z_l) 绕 Y 轴旋转 −p：
//     x' = x_l·cos(p) − z_l·sin(p)
//     y' = y_l                      （Y 轴不变）
//     z' = x_l·sin(p) + z_l·cos(p)
//
// 注意：Livox Mid360 的 IMU 不填充 orientation 四元数（恒为 identity），
//       故 pitch/roll 从加速度计重力方向解算。

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

// 重力模长校验：IMU 输出 g 单位（模长 ≈ 1.0），
// 偏离 1.0 超过 kGTol 时跳过（剧烈加减速时加速度计方向不可靠）。
//
// 2026-09-29 由 0.3 收紧到 0.05：开磨机作业时振动把 |g| 打到 2.79，但仍有大量
// 带大幅横滚的采样落在 ±0.3 窗口内被放行，EMA(alpha=0.1, τ≈50ms) 挡不住这种
// 十几 Hz 的振动，滤波后 roll 仍摆到 −16.4°；节点按 ty = −lidar_z·sin(roll)
// 给整帧点云平移 >100mm（lidar_z=1.0976）→ 定位平移分量被打偏，原地转向后
// /odom_base 虚动 21cm，被 path_follower 判为定位跳变而零速停车退出作业。
// 0.05 仍容许 ±0.3g 以内的正常加减速（0.3g 时 |g|=1.044），但振动尖峰一律丢弃。
constexpr double kGStd = 1.0;
constexpr double kGTol = 0.05;

// 滤波姿态变化率上限（度/秒）：兜底限幅 —— 即便有采样穿透重力门限，也不允许
// 补偿角更快地变化，避免整帧点云被逐帧平移。1.5°/s 在 10Hz 点云下每帧仅
// 0.15°（ty 变化 ≈ 2.9mm），远小于振动穿透时的厘米~分米级跳变。
constexpr double kMaxRateDps = 1.5;

// 时间对齐缓存深度（Python 版 deque(maxlen=200)）
constexpr size_t kImuHistoryMax = 200;

inline double deg2rad(double d) { return d * kDeg2Rad; }
inline double rad2deg(double r) { return r * kRad2Deg; }

// 变化率限幅：lim <= 0 视为不限幅（首帧 / 时间戳异常）
inline double clamp_step(double d, double lim)
{
  if (lim <= 0.0) {
    return d;
  }
  if (d > lim) {
    return lim;
  }
  if (d < -lim) {
    return -lim;
  }
  return d;
}

inline double normalize_angle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

}  // namespace

class LidarTiltCorrection : public rclcpp::Node
{
public:
  LidarTiltCorrection()
  : rclcpp::Node("lidar_tilt_correction")
  {
    // ---- 参数声明（默认值与 Python 版逐一对齐）----
    imu_topic_ = declare_parameter<std::string>("imu_topic", "livox/imu");
    cloud_in_ = declare_parameter<std::string>("cloud_in", "livox/lidar");
    cloud_out_ = declare_parameter<std::string>("cloud_out", "/cloud_tilt_corrected");
    publish_cloud_ = declare_parameter<bool>("publish_cloud", true);
    pitch_offset_ = declare_parameter<double>("pitch_offset", 0.0);
    pitch_alpha_ = declare_parameter<double>("pitch_alpha", 0.1);
    invert_pitch_ = declare_parameter<bool>("invert_pitch", false);
    roll_offset_ = declare_parameter<double>("roll_offset", 0.0);
    roll_alpha_ = declare_parameter<double>("roll_alpha", 0.1);
    invert_roll_ = declare_parameter<bool>("invert_roll", false);
    use_fixed_pitch_ = declare_parameter<bool>("use_fixed_pitch", false);  // true=用固定俯仰角, 不实时算(点云不抖)
    fixed_pitch_deg_ = declare_parameter<double>("fixed_pitch_deg", 0.0);  // 固定俯仰角 (度)
    fixed_roll_deg_ = declare_parameter<double>("fixed_roll_deg", 0.0);    // 固定横滚角 (度)
    use_two_state_ = declare_parameter<bool>("use_two_state", true);       // true=平/斜两状态自动切换
    level_pitch_deg_ = declare_parameter<double>("level_pitch_deg", 0.0);  // 平着跑 pitch (度)
    tilted_pitch_deg_ = declare_parameter<double>("tilted_pitch_deg", 8.7);        // 倾斜跑 pitch (度)
    pitch_threshold_deg_ = declare_parameter<double>("pitch_threshold_deg", 6.0);  // 状态切换阈值 (度)
    hysteresis_deg_ = declare_parameter<double>("hysteresis_deg", 2.0);            // 迟滞 (度)
    lidar_x_ = declare_parameter<double>("lidar_x", -0.3574);  // IMU→雷达 X 偏移 (m)
    lidar_z_ = declare_parameter<double>("lidar_z", 1.0);      // IMU→雷达 Z 偏移 (m)

    // ---- 2D 扫描输出 ----
    wall_scan_out_ = declare_parameter<std::string>("wall_scan_out", "/wall_scan");
    wall_scan_display_out_ = declare_parameter<std::string>(
      "wall_scan_display_out", "/wall_scan_display");
    scan_odom_topic_ = declare_parameter<std::string>("scan_odom_topic", "/odom_base");
    wall_scan_bins_ = static_cast<int>(declare_parameter<int64_t>("wall_scan_bins", 720));
    wall_scan_z_min_ = declare_parameter<double>("wall_scan_z_min", -0.55);
    wall_scan_z_max_ = declare_parameter<double>("wall_scan_z_max", 0.50);
    wall_scan_range_min_ = declare_parameter<double>("wall_scan_range_min", 0.5);
    wall_scan_range_max_ = declare_parameter<double>("wall_scan_range_max", 40.0);
    wall_scan_persist_frames_ = static_cast<int>(declare_parameter<int64_t>(
      "wall_scan_persist_frames", 8));
    wall_scan_persist_frames_ = std::clamp(wall_scan_persist_frames_, 1, 30);
    wall_scan_clear_translation_m_ = declare_parameter<double>(
      "wall_scan_clear_translation_m", 0.03);
    wall_scan_clear_yaw_deg_ = declare_parameter<double>(
      "wall_scan_clear_yaw_deg", 1.0);
    scan_enabled_ = declare_parameter<bool>("scan_enabled", true);

    // ---- 订阅 IMU ----
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, 10,
      std::bind(&LidarTiltCorrection::imu_cb, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "订阅 IMU: %s", imu_topic_.c_str());

    // ---- 订阅 Livox CustomMsg（与 Python 版同 QoS: best_effort / depth 10）----
    const auto best_effort = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    cloud_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      cloud_in_, best_effort,
      std::bind(&LidarTiltCorrection::cloud_cb, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "订阅点云 (CustomMsg): %s", cloud_in_.c_str());

    // ---- 发布矫正后 CustomMsg ----
    // 双头/三头机型的建图与定位直接订阅 /livox/lidar，本路没有消费者。
    if (publish_cloud_) {
      cloud_pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(cloud_out_, 10);
      RCLCPP_INFO(get_logger(), "发布矫正点云 (CustomMsg): %s", cloud_out_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "矫正点云输出已关闭（当前机型直接使用原始点云）");
    }

    wall_scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(wall_scan_out_, 10);
    wall_scan_display_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      wall_scan_display_out_, 10);

    scan_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      scan_odom_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&LidarTiltCorrection::scan_odom_cb, this, std::placeholders::_1));

    // ---- 定时诊断 ----
    diag_timer_ = create_wall_timer(
      std::chrono::milliseconds(2000), std::bind(&LidarTiltCorrection::diag_cb, this));

    RCLCPP_INFO(
      get_logger(),
      "LiDAR 倾斜矫正节点已启动 (pitch=%.1f° roll=%.1f° lidar=(%.3f,0,%.3f))",
      rad2deg(pitch_offset_), rad2deg(roll_offset_), lidar_x_, lidar_z_);
  }

private:
  // ------------------------------------------------------------------
  //  IMU 回调 — 从加速度计提取俯仰角/横滚角（带低通滤波）
  // ------------------------------------------------------------------
  //
  //  ROS 坐标系（x 前、y 左、z 上），雷达水平时 acc ≈ (0, 0, -9.81)
  //    抬头 pitch > 0 时，重力在传感器系 x 轴产生正向分量。
  //      pitch = atan2(acc_x, sqrt(acc_y² + acc_z²))
  //      roll  = atan2(-acc_y, acc_z)      （右倾时 roll > 0）
  //
  //  低通滤波 (EMA)：x_filtered = α·x_raw + (1−α)·x_filtered_prev
  //
  //  另加两道防护（2026-09-29，开磨机作业时振动穿透 EMA 打偏定位）：
  //    1) 重力门限 kGTol 收紧到 0.05，振动尖峰（|g| 可达 2.79）整帧丢弃；
  //    2) 通过门限的帧再按 kMaxRateDps 限幅，保证补偿角变化不会突然拉快。
  void imu_cb(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const double ax = msg->linear_acceleration.x;
    const double ay = msg->linear_acceleration.y;
    const double az = msg->linear_acceleration.z;

    ax_ = ax;
    ay_ = ay;
    az_ = az;
    has_accel_ = true;

    const int64_t t_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    const double g_norm = std::sqrt(ax * ax + ay * ay + az * az);
    ++imu_count_;

    // 原始角始终记录（含被拒帧），诊断日志才能看出"振动多大 / 被拒多少"
    const double pitch_raw = std::atan2(ax, std::sqrt(ay * ay + az * az));
    const double roll_raw = std::atan2(-ay, az);
    last_pitch_raw_ = pitch_raw;
    last_roll_raw_ = roll_raw;

    if (std::fabs(g_norm - kGStd) > kGTol) {
      ++g_reject_count_;
      return;  // 丢弃此帧，保留上一帧姿态
    }

    // 本帧允许的最大变化量（按与上一有效帧的时间差折算）；首帧/时间戳异常时不限幅
    double max_step = 0.0;
    if (last_valid_ns_ > 0 && t_ns > last_valid_ns_) {
      max_step = kMaxRateDps * kDeg2Rad * (static_cast<double>(t_ns - last_valid_ns_) * 1e-9);
    }
    last_valid_ns_ = t_ns;

    if (!has_pitch_) {
      latest_pitch_ = pitch_raw;
      has_pitch_ = true;
    } else {
      const double target = pitch_alpha_ * pitch_raw + (1.0 - pitch_alpha_) * latest_pitch_;
      latest_pitch_ += clamp_step(target - latest_pitch_, max_step);
    }

    if (!has_roll_) {
      latest_roll_ = roll_raw;
      has_roll_ = true;
    } else {
      const double target = roll_alpha_ * roll_raw + (1.0 - roll_alpha_) * latest_roll_;
      latest_roll_ += clamp_step(target - latest_roll_, max_step);
    }

    // 缓存带时间戳的滤波姿态, 供点云帧时间对齐
    imu_history_.emplace_back(t_ns, latest_pitch_, latest_roll_);
    if (imu_history_.size() > kImuHistoryMax) {
      imu_history_.pop_front();
    }
  }

  // 返回 t_ns 时刻(之前最近)的滤波姿态; 无缓存返回 false
  bool pose_at(int64_t t_ns, double & pitch, double & roll) const
  {
    if (imu_history_.empty()) {
      return false;
    }
    // 从后往前找时间戳 <= t_ns 的最近一帧 (时间单调递增)
    for (auto it = imu_history_.crbegin(); it != imu_history_.crend(); ++it) {
      if (std::get<0>(*it) <= t_ns) {
        pitch = std::get<1>(*it);
        roll = std::get<2>(*it);
        return true;
      }
    }
    // 点云时间早于最早缓存, 退回最早一帧
    pitch = std::get<1>(imu_history_.front());
    roll = std::get<2>(imu_history_.front());
    return true;
  }

  // ------------------------------------------------------------------
  //  CustomMsg 回调 — 矫正点云（原地改写并复用同一 msg，不做整体拷贝）
  // ------------------------------------------------------------------
  void cloud_cb(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
  {
    double p = 0.0;
    double r = 0.0;

    if (use_two_state_) {
      // 两状态自动切换: 实时 pitch 只判状态(平/斜), 矫正用固定值(不抖)
      if (has_pitch_) {
        const double th = deg2rad(pitch_threshold_deg_);
        const double hy = deg2rad(hysteresis_deg_);
        if (latest_pitch_ > th + hy) {
          state_tilted_ = true;
        } else if (latest_pitch_ < th - hy) {
          state_tilted_ = false;
        }
      }
      p = deg2rad(state_tilted_ ? tilted_pitch_deg_ : level_pitch_deg_);
      r = deg2rad(fixed_roll_deg_);
    } else if (use_fixed_pitch_) {
      // 固定俯仰角模式: 不实时算 pitch, 消除点云抖动
      p = deg2rad(fixed_pitch_deg_);
      r = deg2rad(fixed_roll_deg_);
    } else {
      // 用点云帧时刻对齐的 IMU 姿态(而非最新), 保证与 IMU 时间同步
      const int64_t t_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
      double pitch = 0.0;
      double roll = 0.0;
      if (!pose_at(t_ns, pitch, roll)) {
        publish_cloud_and_scan(*msg);
        return;
      }
      // 应用偏移 + 可选反转
      p = pitch + pitch_offset_;
      r = roll + roll_offset_;
    }

    if (invert_pitch_) {
      p = -p;
    }
    if (invert_roll_) {
      r = -r;
    }

    // 小角度直通
    if (std::fabs(p) < 1e-6 && std::fabs(r) < 1e-6) {
      publish_cloud_and_scan(*msg);
      return;
    }

    // 雷达相对 IMU 的偏移 (lx, 0, lz) 在旋转后的平移补偿
    const double cos_p = std::cos(p);
    const double sin_p = std::sin(p);
    const double cos_r = std::cos(r);
    const double sin_r = std::sin(r);
    const double lx = lidar_x_;
    const double lz = lidar_z_;
    const double tx = lx * (cos_p - 1.0) - lz * cos_r * sin_p;
    const double ty = -lz * sin_r;
    const double tz = -lx * sin_p + lz * (cos_r * cos_p - 1.0);

    // 原地逐点改写 (保留 offset_time/reflectivity/tag/line)
    for (auto & pt : msg->points) {
      const double x = pt.x;
      const double y = pt.y;
      const double z = pt.z;
      const double x1 = x * cos_p - z * sin_p;
      const double z1 = x * sin_p + z * cos_p;
      const double y2 = y * cos_r - z1 * sin_r;
      const double z2 = y * sin_r + z1 * cos_r;
      pt.x = static_cast<float>(x1 + tx);
      pt.y = static_cast<float>(y2 + ty);
      pt.z = static_cast<float>(z2 + tz);
    }

    publish_cloud_and_scan(*msg);
  }

  static double quaternion_yaw(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void scan_odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto & pose = msg->pose.pose;
    scan_prior_.x = pose.position.x;
    scan_prior_.y = pose.position.y;
    scan_prior_.yaw = normalize_angle(quaternion_yaw(pose.orientation));
    scan_prior_.valid = std::isfinite(scan_prior_.x) &&
      std::isfinite(scan_prior_.y) && std::isfinite(scan_prior_.yaw);
  }

  void publish_cloud_and_scan(const livox_ros_driver2::msg::CustomMsg & msg)
  {
    if (cloud_pub_ && cloud_pub_->get_subscription_count() > 0) {
      cloud_pub_->publish(msg);
    }
    ++pc_count_;
    publish_scan(msg);
  }

  void publish_scan(const livox_ros_driver2::msg::CustomMsg & msg)
  {
    if (!scan_enabled_ || wall_scan_bins_ < 16) {
      return;
    }

    const int bins = std::max(16, wall_scan_bins_);
    const double angle_min = -kPi;
    const double angle_increment = 2.0 * kPi / static_cast<double>(bins);
    std::vector<float> ranges(
      static_cast<size_t>(bins), std::numeric_limits<float>::infinity());

    for (const auto & point : msg.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      if (point.z < wall_scan_z_min_ || point.z > wall_scan_z_max_) {
        continue;
      }
      const double range = std::hypot(
        static_cast<double>(point.x), static_cast<double>(point.y));
      if (range < wall_scan_range_min_ || range > wall_scan_range_max_) {
        continue;
      }
      const double angle = std::atan2(
        static_cast<double>(point.y), static_cast<double>(point.x));
      int index = static_cast<int>(std::floor((angle - angle_min) / angle_increment));
      index = std::clamp(index, 0, bins - 1);
      ranges[static_cast<size_t>(index)] = std::min(
        ranges[static_cast<size_t>(index)], static_cast<float>(range));
    }

    sensor_msgs::msg::LaserScan scan;
    scan.header = msg.header;
    scan.angle_min = static_cast<float>(angle_min);
    scan.angle_max = static_cast<float>(angle_min + angle_increment * (bins - 1));
    scan.angle_increment = static_cast<float>(angle_increment);
    scan.time_increment = 0.0f;
    scan.scan_time = 0.1f;
    scan.range_min = static_cast<float>(wall_scan_range_min_);
    scan.range_max = static_cast<float>(wall_scan_range_max_);
    scan.ranges = ranges;
    wall_scan_pub_->publish(scan);

    // Livox MID360 uses a sparse sampling pattern. Keep a short rolling
    // history only for visualization, rejecting one-frame near reflections
    // while preserving a persistent near wall. Raw /wall_scan remains the
    // current-frame input for consumers.
    const bool scan_pose_moved = wall_scan_history_anchor_valid_ && (
      std::hypot(
        scan_prior_.x - wall_scan_history_x_,
        scan_prior_.y - wall_scan_history_y_) >
        wall_scan_clear_translation_m_ ||
      std::fabs(normalize_angle(
        scan_prior_.yaw - wall_scan_history_yaw_)) >
        deg2rad(wall_scan_clear_yaw_deg_));
    if (!scan_prior_.valid || scan_pose_moved ||
      (!wall_scan_history_.empty() &&
      wall_scan_history_.back().size() != ranges.size()))
    {
      wall_scan_history_.clear();
      wall_scan_previous_.clear();
      wall_scan_switch_count_.clear();
      wall_scan_missing_count_.clear();
      wall_scan_history_anchor_valid_ = false;
    }
    if (wall_scan_persist_frames_ <= 1) {
      wall_scan_history_.clear();
      wall_scan_previous_.clear();
      wall_scan_switch_count_.clear();
      wall_scan_missing_count_.clear();
    } else {
      if (!wall_scan_history_anchor_valid_ && scan_prior_.valid) {
        wall_scan_history_x_ = scan_prior_.x;
        wall_scan_history_y_ = scan_prior_.y;
        wall_scan_history_yaw_ = scan_prior_.yaw;
        wall_scan_history_anchor_valid_ = true;
      }
      wall_scan_history_.push_back(ranges);
      while (static_cast<int>(wall_scan_history_.size()) >
        wall_scan_persist_frames_)
      {
        wall_scan_history_.pop_front();
      }
    }
    std::vector<float> display_ranges = ranges;
    wall_scan_switch_count_.resize(display_ranges.size(), 0);
    wall_scan_missing_count_.resize(display_ranges.size(), 0);
    if (wall_scan_history_.size() > 1) {
      for (size_t i = 0; i < display_ranges.size(); ++i) {
        std::array<float, 30> samples{};
        size_t sample_count = 0;
        for (const auto & history_ranges : wall_scan_history_) {
          if (std::isfinite(history_ranges[i])) {
            samples[sample_count++] = history_ranges[i];
          }
        }
        if (sample_count == 0) {
          display_ranges[i] = std::numeric_limits<float>::infinity();
        } else {
          std::sort(samples.begin(), samples.begin() + sample_count);
          const bool has_previous =
            i < wall_scan_previous_.size() &&
            std::isfinite(wall_scan_previous_[i]);
          const float previous = has_previous
            ? wall_scan_previous_[i]
            : std::numeric_limits<float>::infinity();
          size_t chosen_start = 0;
          size_t chosen_count = 0;
          size_t cluster_start = 0;
          size_t locked_start = 0;
          size_t locked_count = 0;
          for (size_t end = 1; end <= sample_count; ++end) {
            if (end == sample_count ||
              samples[end] - samples[end - 1] > 0.20f)
            {
              const size_t cluster_count = end - cluster_start;
              if (has_previous &&
                previous >= samples[cluster_start] - 0.25f &&
                previous <= samples[end - 1] + 0.25f)
              {
                locked_start = cluster_start;
                locked_count = cluster_count;
              }
              if (cluster_count >= 2 && (chosen_count == 0 ||
                samples[cluster_start + cluster_count / 2] <
                samples[chosen_start + chosen_count / 2]))
              {
                chosen_start = cluster_start;
                chosen_count = cluster_count;
              }
              cluster_start = end;
            }
          }
          if (locked_count > 0) {
            chosen_start = locked_start;
            chosen_count = locked_count;
          } else if (chosen_count == 0) {
            chosen_start = 0;
            chosen_count = sample_count;
          }
          const float candidate = samples[chosen_start + chosen_count / 2];
          const float previous_range = i < wall_scan_previous_.size()
            ? wall_scan_previous_[i]
            : std::numeric_limits<float>::infinity();
          if (!std::isfinite(previous_range)) {
            display_ranges[i] = candidate;
            wall_scan_switch_count_[i] = 0;
            wall_scan_missing_count_[i] = 0;
          } else {
            const float delta = std::fabs(candidate - previous_range);
            if (delta <= 0.25f) {
              display_ranges[i] = 0.97f * previous_range + 0.03f * candidate;
              wall_scan_switch_count_[i] = 0;
              wall_scan_missing_count_[i] = 0;
            } else if (delta <= 0.75f) {
              display_ranges[i] = 0.97f * previous_range + 0.03f * candidate;
              wall_scan_switch_count_[i] = 0;
              wall_scan_missing_count_[i] = 0;
            } else if (++wall_scan_switch_count_[i] >= 30) {
              display_ranges[i] = candidate;
              wall_scan_switch_count_[i] = 0;
              wall_scan_missing_count_[i] = 0;
            } else {
              display_ranges[i] = previous_range;
            }
          }
        }
      }
    }
    for (size_t i = 0; i < display_ranges.size(); ++i) {
      const float previous = i < wall_scan_previous_.size()
        ? wall_scan_previous_[i]
        : std::numeric_limits<float>::infinity();
      if (std::isfinite(previous) && !std::isfinite(display_ranges[i])) {
        if (++wall_scan_missing_count_[i] <= 10) {
          display_ranges[i] = previous;
        }
      }
    }
    wall_scan_previous_ = display_ranges;

    scan.scan_time = static_cast<float>(
      0.1 * static_cast<double>(std::max<size_t>(1, wall_scan_history_.size())));
    scan.ranges = std::move(display_ranges);
    wall_scan_display_pub_->publish(scan);
  }

  // ------------------------------------------------------------------
  //  定时诊断（格式与 Python 版一致，实测验证靠它读帧数）
  // ------------------------------------------------------------------
  void diag_cb()
  {
    char pitch_buf[32] = "N/A";
    char raw_p_buf[32] = "N/A";
    char roll_buf[32] = "N/A";
    char raw_r_buf[32] = "N/A";
    if (has_pitch_) {
      std::snprintf(pitch_buf, sizeof(pitch_buf), "%.2f°", rad2deg(latest_pitch_));
      std::snprintf(raw_p_buf, sizeof(raw_p_buf), "%.2f°", rad2deg(last_pitch_raw_));
      std::snprintf(roll_buf, sizeof(roll_buf), "%.2f°", rad2deg(latest_roll_));
      std::snprintf(raw_r_buf, sizeof(raw_r_buf), "%.2f°", rad2deg(last_roll_raw_));
    }

    char accel_buf[96] = "";
    if (has_accel_) {
      std::snprintf(
        accel_buf, sizeof(accel_buf), "ax=%.2f ay=%.2f az=%.2f", ax_, ay_, az_);
    }

    RCLCPP_INFO(
      get_logger(),
      "IMU %ld 帧 (重力门限拒 %ld) | 点云 %ld 帧 | pitch: %s (raw: %s) roll: %s (raw: %s) | accel: %s",
      static_cast<long>(imu_count_), static_cast<long>(g_reject_count_),
      static_cast<long>(pc_count_),
      pitch_buf, raw_p_buf, roll_buf, raw_r_buf, accel_buf);
  }

  // ---- 参数 ----
  std::string imu_topic_;
  std::string cloud_in_;
  std::string cloud_out_;
  bool publish_cloud_{true};
  double pitch_offset_{0.0};
  double pitch_alpha_{0.1};
  bool invert_pitch_{false};
  double roll_offset_{0.0};
  double roll_alpha_{0.1};
  bool invert_roll_{false};
  bool use_fixed_pitch_{false};
  double fixed_pitch_deg_{0.0};
  double fixed_roll_deg_{0.0};
  bool use_two_state_{true};
  double level_pitch_deg_{0.0};
  double tilted_pitch_deg_{8.7};
  double pitch_threshold_deg_{6.0};
  double hysteresis_deg_{2.0};
  double lidar_x_{-0.3574};
  double lidar_z_{1.0};

  // ---- 2D 扫描参数 ----
  std::string wall_scan_out_;
  std::string wall_scan_display_out_;
  std::string scan_odom_topic_;
  int wall_scan_bins_{720};
  double wall_scan_z_min_{-0.55};
  double wall_scan_z_max_{0.50};
  double wall_scan_range_min_{0.5};
  double wall_scan_range_max_{40.0};
  int wall_scan_persist_frames_{8};
  std::deque<std::vector<float>> wall_scan_history_;
  std::vector<float> wall_scan_previous_;
  std::vector<int> wall_scan_switch_count_;
  std::vector<int> wall_scan_missing_count_;
  bool wall_scan_history_anchor_valid_{false};
  double wall_scan_history_x_{0.0};
  double wall_scan_history_y_{0.0};
  double wall_scan_history_yaw_{0.0};
  double wall_scan_clear_translation_m_{0.03};
  double wall_scan_clear_yaw_deg_{1.0};
  bool scan_enabled_{true};

  struct ScanPrior {
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    bool valid{false};
  };
  ScanPrior scan_prior_;

  // ---- 状态 ----
  double latest_pitch_{0.0};
  double latest_roll_{0.0};
  bool has_pitch_{false};
  bool has_roll_{false};
  bool state_tilted_{false};  // 两状态模式当前状态: false=平 / true=斜
  double ax_{0.0}, ay_{0.0}, az_{0.0};
  bool has_accel_{false};
  double last_pitch_raw_{0.0};
  double last_roll_raw_{0.0};
  int64_t last_valid_ns_{0};  // 上一通过重力门限的 IMU 时间戳 (ns), 供变化率限幅折算
  long g_reject_count_{0};    // 被重力门限拒掉的帧数 (诊断用)
  long imu_count_{0};
  long pc_count_{0};
  std::deque<std::tuple<int64_t, double, double>> imu_history_;

  // ---- ROS 接口 ----
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr cloud_sub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr wall_scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr wall_scan_display_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr scan_odom_sub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv)
{
  // 倾斜矫正参数文件(由后端参数设置页保存时渲染, 见 app/services/robot_param_apply.py)。
  // 节点自己定位并注入, 而不是写进启动命令(start.sh 4e-2 / ltc_ctl.sh): 后者会把
  // "参数来源"分散到多处, 漏改一处就会"部署启动"与"重启启动"读不同参数(同类漂移
  // 事故见 path_follower.py 里的说明)。文件不存在则退回 declare_parameter 默认值。
  std::vector<std::string> args(argv, argv + argc);
  const char * home = std::getenv("HOME");
  if (home != nullptr) {
    // 候选序与写入侧同口径（app/services/robot_param_apply.py 的 write_params，
    // 唯一实现见 robot_actions/paths.py 的 ROS_WS_CANDIDATES / node_params_path）：
    // 本机家目录优先，再逐个别名家目录，旧位置 ~/sb/v2.0/ros_ws（存量车未搬迁成功）
    // 兜底。C++ 侧 import 不到 Python，故本地再列一遍 —— **改那一处须同步这里**。
    // 曾写死 <HOME>/ros_ws：工作区被判在旧位置时读不到参数、静默退回 declare 默认值。
    const std::string home_s(home);
    const std::string ws_candidates[] = {
      home_s + "/ros_ws", "/home/linaro/ros_ws", "/home/ubuntu/ros_ws",
      home_s + "/sb/v2.0/ros_ws", "/home/linaro/sb/v2.0/ros_ws",
      "/home/ubuntu/sb/v2.0/ros_ws",
    };
    for (const auto & ws : ws_candidates) {
      const std::string params_file = ws + "/params/lidar_tilt_correction.yaml";
      std::ifstream probe(params_file);
      if (probe.good()) {
        args.push_back("--ros-args");
        args.push_back("--params-file");
        args.push_back(params_file);
        break;
      }
    }
  }
  std::vector<const char *> argv_v;
  argv_v.reserve(args.size());
  for (const auto & a : args) {
    argv_v.push_back(a.c_str());
  }
  rclcpp::init(static_cast<int>(argv_v.size()), argv_v.data());
  rclcpp::spin(std::make_shared<LidarTiltCorrection>());
  rclcpp::shutdown();
  return 0;
}
