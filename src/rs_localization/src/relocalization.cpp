#include "frames.hpp"
#include "robot_path.hpp"

#include <chrono>
#include <deque>
#include <mutex>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <kiss_matcher/KISSMatcher.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace rs_localization
{
using Clock = std::chrono::steady_clock;
using Scan = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;
using Twist = geometry_msgs::msg::Twist;
using PointCloud = small_gicp::PointCloud;
using KdTree = small_gicp::KdTree<PointCloud>;
using XYZ = pcl::PointCloud<pcl::PointXYZ>;

class Relocalization : public rclcpp::Node
{
public:
  Relocalization()
  : Node("relocalization"), broadcaster_(*this), robot_path_(*this)
  {
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    const auto path = declare_parameter("pcd_path", "");
    const double kiss_voxel = declare_parameter("kiss_voxel_size", 0.5);
    voxel_ = declare_parameter("gicp_voxel_size", 0.25);
    neighbors_ = declare_parameter("gicp_neighbors", 15);
    settings_.num_threads = declare_parameter("gicp_threads", 4);
    settings_.max_correspondence_distance = declare_parameter("gicp_max_distance", 1.0);
    min_inliers_ = declare_parameter("kiss_min_inliers", 12);
    overlap_ = declare_parameter("min_overlap", 0.45);
    validation_distance_ = declare_parameter("validation_distance", 0.45);
    max_shift_ = declare_parameter("max_tracking_translation", 0.75);
    max_angle_ = declare_parameter("max_tracking_rotation", 0.26);
    global_scans_ = declare_parameter("global_scan_count", 8);
    tracking_scans_ = declare_parameter("tracking_scan_count", 3);
    max_failures_ = declare_parameter("max_tracking_failures", 3);
    timeout_ = std::chrono::duration<double>(declare_parameter("tracking_timeout", 2.0));
    cooldown_ = std::chrono::duration<double>(declare_parameter("global_retry_period", 2.0));
    // TF 策略：失定位时继续以最后一次有效 map->odom 发布，依赖 LIO 递推，TF 树不断开
    hold_tf_when_lost_ = declare_parameter("hold_tf_when_lost", true);
    // 地面机器人：map->odom 只保留 x, y, yaw（z/roll/pitch 归零），避免 Nav2 看到 z 漂移
    planar_ = declare_parameter("planar_map_to_odom", false);
    tf_future_offset_ = declare_parameter("tf_future_offset", 0.0);
    // 初始位姿提示（map 系下 base 位姿）：跳过 KISS-Matcher，直接以提示为初值做 small_gicp
    //   来源：参数 initial_pose.enabled/x/y/yaw（仿真已知出生点）或 RViz "2D Pose Estimate"(/initialpose)
    // 失定位后 LIO 递推：保持最后有效 map->odom，继续发布 /global_pose 与 ready=true，
    // 同时以递推位姿为初值做局部 GICP 重新匹配；超过时长/距离才判定 LOST 并转全局 KISS-Matcher
    // 跟踪中 map->odom 每次修正只走一部分（低通），避免 GICP 小跳变让控制器看到路径来回横移
    tf_smoothing_ = declare_parameter("tf_smoothing", 0.3);
    dr_timeout_ = declare_parameter("dead_reckoning.timeout", 60.0);
    dr_distance_ = declare_parameter("dead_reckoning.max_distance", 15.0);
    dr_retry_ = std::chrono::duration<double>(declare_parameter("dead_reckoning.retry_period", 0.5));
    hint_yaw_offsets_ = declare_parameter("initial_pose.yaw_search", std::vector<double>{0.0, 0.35, -0.35, 0.7, -0.7});
    if (declare_parameter("initial_pose.enabled", false)) {
      const double x = declare_parameter("initial_pose.x", 0.0);
      const double y = declare_parameter("initial_pose.y", 0.0);
      const double yaw = declare_parameter("initial_pose.yaw", 0.0);
      Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
      hint.translation() << x, y, 0.0;
      hint.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      map_from_base_hint_ = hint;
      RCLCPP_INFO(get_logger(), "Initial pose hint: x=%.2f y=%.2f yaw=%.2f", x, y, yaw);
    }

    if (!(kiss_voxel > 0 && voxel_ > 0 && neighbors_ >= 5 && settings_.num_threads > 0 &&
      settings_.max_correspondence_distance > 0 && min_inliers_ >= 3 &&
      overlap_ > 0 && overlap_ <= 1 && validation_distance_ > 0 &&
      max_shift_ > 0 && max_angle_ > 0 && global_scans_ >= tracking_scans_ &&
      tracking_scans_ > 0 && max_failures_ > 0 && timeout_.count() > 0 && cooldown_.count() > 0))
    {
      throw std::invalid_argument("Invalid registration parameters");
    }

    XYZ map;
    if (path.empty() || pcl::io::loadPCDFile(path, map) != 0) {
      throw std::runtime_error("Cannot load prior PCD: " + path);
    }
    PointCloud map_points;
    append_points(map, map_points);
    if (map_points.size() < min_points()) {
      throw std::runtime_error("Prior PCD contains too few finite points: " + path);
    }
    std::tie(target_, target_tree_) = small_gicp::preprocess_points(
      map_points, voxel_, neighbors_, settings_.num_threads);
    if (target_->size() < min_points()) {
      throw std::runtime_error("Prior PCD is too sparse after downsampling: " + path);
    }
    kiss_target_ = kiss_points(*small_gicp::voxelgrid_sampling(map_points, kiss_voxel * 0.5));
    if (kiss_target_.size() < min_points()) {
      throw std::runtime_error("Prior PCD is too sparse for KISS-Matcher: " + path);
    }
    matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(static_cast<float>(kiss_voxel));
    RCLCPP_INFO(get_logger(), "Loaded prior map with %zu GICP points", target_->size());
    map_pub_ = create_publisher<Scan>("global_map_cloud", rclcpp::QoS(1).reliable().transient_local());
    Scan map_message;
    pcl::toROSMsg(map, map_message);
    map_message.header.frame_id = "map";
    map_pub_->publish(std::move(map_message));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("global_pose", 10);
    ready_pub_ = create_publisher<std_msgs::msg::Bool>("localization/ready",
      rclcpp::QoS(1).reliable().transient_local());
    if (declare_parameter("gate_navigation_commands", false)) {
      velocity_pub_ = create_publisher<Twist>("cmd_vel", 10);
      velocity_sub_ = create_subscription<Twist>("cmd_vel_localized", 10, [this](const Twist & command) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ready_.value_or(false)) {
          velocity_pub_->publish(command);
        }
      });
    }
    state_pub_ = create_publisher<std_msgs::msg::String>("localization/state",
      rclcpp::QoS(1).reliable().transient_local());
    set_ready(false);
    publish_state("INITIALIZING");
    scan_sub_ = create_subscription<Scan>("registered_scan", rclcpp::SensorDataQoS(),
      [this](const Scan & message) { receive_scan(message); });
    initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 1,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped & message) {
        Eigen::Isometry3d hint;
        tf2::fromMsg(message.pose.pose, hint);
        std::lock_guard<std::mutex> lock(mutex_);
        map_from_base_hint_ = hint;
        map_from_odom_.reset();          // 人工给定位姿：放弃当前跟踪，立即重新配准
        dr_map_from_odom_.reset();
        last_global_attempt_ = Clock::time_point{};
        set_ready(false);
        RCLCPP_INFO(get_logger(), "Received /initialpose x=%.2f y=%.2f", hint.translation().x(), hint.translation().y());
      });
    odom_sub_ = create_subscription<Odometry>("odom", 20,
      [this](const Odometry & message) { publish_pose(message); });
    worker_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    match_timer_ = create_wall_timer(std::chrono::milliseconds(250),
      [this] { register_scan(); }, worker_);
    status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = Clock::now();
      if ((!is_tracking(now) && !dead_reckoning_valid()) || now - last_pose_ > timeout_) {
        set_ready(false);
      }
    });
  }

private:
  struct BufferedScan
  {
    PointCloud::ConstPtr points;
    rclcpp::Time stamp;
    Clock::time_point received;
    size_t sequence;
  };

  size_t min_points() const {return static_cast<size_t>(neighbors_) * 3;}

  static void append_points(const XYZ & input, PointCloud & output)
  {
    for (const auto & p : input) {
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
        output.points.emplace_back(p.x, p.y, p.z, 1.0);
      }
    }
  }

  static std::vector<Eigen::Vector3f> kiss_points(const PointCloud & cloud)
  {
    std::vector<Eigen::Vector3f> points;
    points.reserve(cloud.size());
    for (const auto & point : cloud.points) {
      points.push_back(point.head<3>().cast<float>());
    }
    return points;
  }

  bool is_tracking(Clock::time_point now) const
  {
    return map_from_odom_ && now - accepted_scan_->received <= timeout_;
  }

  void set_ready(bool ready)
  {
    if (ready_ && *ready_ == ready) {
      return;
    }
    if (!ready && ready_.value_or(false)) {
      robot_path_.reset();
      if (velocity_pub_) {
        velocity_pub_->publish(Twist{});
      }
    }
    ready_ = ready;
    std_msgs::msg::Bool message;
    message.data = ready;
    ready_pub_->publish(message);
  }

  void receive_scan(const Scan & message)
  {
    if (message.header.frame_id != "odom" || message.data.empty()) {
      return;
    }
    const rclcpp::Time stamp(message.header.stamp);
    XYZ cloud;
    pcl::fromROSMsg(message, cloud);
    auto points = std::make_shared<PointCloud>();
    append_points(cloud, *points);
    if (points->empty() || stamp.nanoseconds() == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scans_.empty() && stamp < scans_.back().stamp) {
      scans_.clear();
      map_from_odom_.reset();
      dr_map_from_odom_.reset();
      tf_map_from_odom_.reset();   // 时间回跳（bag 循环 / LIO 重启）：旧 map->odom 不再有效
      ++scan_epoch_;
      set_ready(false);
    }
    scans_.push_back({std::move(points), stamp, Clock::now(), ++sequence_});
    if (scans_.size() > static_cast<size_t>(global_scans_)) {
      scans_.pop_front();
    }
  }

  void publish_state(const std::string & state)
  {
    if (state == loc_state_) {
      return;
    }
    RCLCPP_INFO(get_logger(), "localization state: %s -> %s", loc_state_.c_str(), state.c_str());
    loc_state_ = state;
    std_msgs::msg::String m;
    m.data = state;
    state_pub_->publish(m);
  }

  // 进入 LIO 递推（调用方持锁）
  void enter_dead_reckoning(const Eigen::Isometry3d & map_from_odom)
  {
    dr_map_from_odom_ = map_from_odom;
    dr_start_ = Clock::now();
    dr_start_odom_ = last_odom_from_base_ ? last_odom_from_base_->translation() : Eigen::Vector3d::Zero();
    map_from_odom_.reset();
    last_dr_attempt_ = Clock::time_point{};
    publish_state("DEAD_RECKONING");
    RCLCPP_WARN(get_logger(), "GICP tracking lost: LIO dead reckoning, re-matching around the last pose");
  }

  bool dead_reckoning_valid() const
  {
    if (!dr_map_from_odom_) {
      return false;
    }
    const double dt = std::chrono::duration<double>(Clock::now() - dr_start_).count();
    const double dist = last_odom_from_base_ ?
      (last_odom_from_base_->translation() - dr_start_odom_).head<2>().norm() : 0.0;
    return dt <= dr_timeout_ && dist <= dr_distance_;
  }

  void publish_pose(const Odometry & message)
  {
    if (message.header.frame_id != "odom" || message.child_frame_id != base_frame_) {
      return;
    }
    const rclcpp::Time stamp(message.header.stamp);
    Eigen::Isometry3d odom_from_base;
    tf2::fromMsg(message.pose.pose, odom_from_base);
    if (!odom_from_base.matrix().allFinite()) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    last_odom_from_base_ = odom_from_base;
    const auto now = Clock::now();
    const bool tracking = is_tracking(now) &&
      std::abs((stamp - accepted_scan_->stamp).seconds()) <= timeout_.count();

    // 1) TF：跟踪中用当前估计；失定位时保持最后一次有效值（LIO 递推），树不断开
    const auto & tf_source = tracking ? map_from_odom_ : tf_map_from_odom_;
    if (tf_source && (tracking || (hold_tf_when_lost_ && !dead_reckoning_valid()))) {
      broadcaster_.sendTransform(stamped_transform(
          *tf_source, stamp + rclcpp::Duration::from_seconds(tf_future_offset_), "map", "odom"));
    }

    // 2) /global_pose：跟踪中用配准结果；递推中用保持的 map->odom × LIO 位姿；超限才停止
    const bool dr = !tracking && dead_reckoning_valid();
    if (!tracking && !dr) {
      if (dr_map_from_odom_) {
        dr_map_from_odom_.reset();
        publish_state("LOST");
        RCLCPP_ERROR(get_logger(), "Dead reckoning limit reached: localization LOST, global relocalization");
      }
      set_ready(false);
      return;
    }
    if (tracking) {
      publish_state("TRACKING");
    }
    const Eigen::Isometry3d & map_from_odom = tracking ? *map_from_odom_ : *dr_map_from_odom_;
    if (dr) {
      broadcaster_.sendTransform(stamped_transform(
          map_from_odom, stamp + rclcpp::Duration::from_seconds(tf_future_offset_), "map", "odom"));
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = "map";
    const Eigen::Isometry3d map_from_base = map_from_odom * odom_from_base;
    pose.pose = tf2::toMsg(map_from_base);
    pose_pub_->publish(pose);
    robot_path_.append(pose);
    last_pose_ = now;
    set_ready(true);
  }

  static Eigen::Isometry3d planarize(const Eigen::Isometry3d & transform)
  {
    const double yaw = std::atan2(transform.linear()(1, 0), transform.linear()(0, 0));
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    out.translation() << transform.translation().x(), transform.translation().y(), 0.0;
    return out;
  }

  void register_scan()
  {
    std::deque<BufferedScan> window;
    std::optional<Eigen::Isometry3d> previous;
    size_t epoch;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = Clock::now();
      if (map_from_odom_ && !is_tracking(now)) {
        enter_dead_reckoning(*map_from_odom_);
      }
      while (!scans_.empty() && now - scans_.front().received > timeout_) {
        scans_.pop_front();
      }
      previous = map_from_odom_;
      const bool dr_seed = !previous && dead_reckoning_valid();
      if (dr_seed) {
        hint_seed_ = *dr_map_from_odom_;                                       // 以递推位姿为初值局部匹配
        hint_pivot_ = (*dr_map_from_odom_ * *last_odom_from_base_).translation();
      } else if (!previous && map_from_base_hint_ && last_odom_from_base_) {
        hint_seed_ = *map_from_base_hint_ * last_odom_from_base_->inverse();   // ^mapT_odom 初值
        hint_pivot_ = map_from_base_hint_->translation();
      } else {
        hint_seed_.reset();
      }
      const auto required = static_cast<size_t>(previous ? tracking_scans_ : global_scans_);
      if (scans_.size() < required || scans_.back().sequence == processed_sequence_ ||
        (!previous && !dr_seed && now - last_global_attempt_ < cooldown_) ||
        (dr_seed && now - last_dr_attempt_ < dr_retry_))
      {
        return;
      }
      if (dr_seed) {
        last_dr_attempt_ = now;
      }
      window.assign(scans_.end() - required, scans_.end());
      epoch = scan_epoch_;
      processed_sequence_ = window.back().sequence;
      if (!previous && !dr_seed) {
        last_global_attempt_ = now;
      }
    }

    PointCloud combined;
    for (const auto & scan : window) {
      combined.points.insert(combined.points.end(), scan.points->points.begin(), scan.points->points.end());
    }
    std::optional<Eigen::Isometry3d> candidate;
    if (combined.size() >= min_points()) {
      try {
        candidate = align(combined, previous);
      } catch (const std::exception & ex) {
        RCLCPP_WARN(get_logger(), "Registration failed: %s", ex.what());
      }
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const auto & latest = window.back();
    if (epoch != scan_epoch_ || Clock::now() - latest.received > timeout_)
    {
      return;
    }
    if (candidate && !previous) {
      map_from_base_hint_.reset();       // 提示只用于本次初始化
      hint_seed_.reset();
      if (dr_map_from_odom_) {
        RCLCPP_INFO(get_logger(), "Re-matched during dead reckoning, back to tracking");
      }
      dr_map_from_odom_.reset();
    }
    if (candidate) {
      if (planar_) {
        *candidate = planarize(*candidate);
      }
      if (previous && tf_smoothing_ > 0.0 && tf_smoothing_ < 1.0) {
        const double a = tf_smoothing_;
        const Eigen::Vector3d t = (1 - a) * previous->translation() + a * candidate->translation();
        const Eigen::Quaterniond q = Eigen::Quaterniond(previous->linear()).slerp(a, Eigen::Quaterniond(candidate->linear()));
        candidate->linear() = q.toRotationMatrix();
        candidate->translation() = t;
      }
      map_from_odom_ = candidate;
      tf_map_from_odom_ = candidate;
      accepted_scan_ = latest;
      failures_ = 0;
      if (!previous) {
        RCLCPP_INFO(get_logger(), "KISS-Matcher initialization verified by small_gicp");
      }
    } else if (previous && ++failures_ >= max_failures_) {
      enter_dead_reckoning(*previous);
    } else if (!previous && !dr_map_from_odom_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for valid global alignment");
    }
  }

  // 以提示位姿为中心，尝试若干 yaw 偏差，取重叠率最高且达标的结果
  std::optional<Eigen::Isometry3d> align_from_hint(const PointCloud & source, const Eigen::Isometry3d & seed)
  {
    std::optional<Eigen::Isometry3d> best;
    double best_ratio = 0.0;
    for (const double dyaw : hint_yaw_offsets_) {
      Eigen::Isometry3d init = seed;
      // 绕机器人当前位置旋转：seed * odom_from_base 的位置不变
      const Eigen::Vector3d pivot = hint_pivot_;
      init.pretranslate(-pivot);
      init.prerotate(Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()));
      init.pretranslate(pivot);
      const auto result = small_gicp::align(*target_, source, *target_tree_, init, settings_);
      if (!result.converged || !result.T_target_source.matrix().allFinite()) {
        continue;
      }
      size_t close = 0;
      for (const auto & point : source.points) {
        size_t index = 0;
        double distance = 0.0;
        if (target_tree_->nearest_neighbor_search(result.T_target_source.matrix() * point, &index, &distance) &&
          distance <= validation_distance_ * validation_distance_) {++close;}
      }
      const double ratio = static_cast<double>(close) / source.size();
      if (ratio > best_ratio) {best_ratio = ratio; best = result.T_target_source;}
    }
    last_overlap_ = best_ratio;
    if (!best || best_ratio < overlap_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "Hint alignment rejected: best overlap=%.2f (need %.2f). Check the hint position/yaw", best_ratio, overlap_);
      return std::nullopt;
    }
    RCLCPP_INFO(get_logger(), "Aligned from pose hint, overlap=%.2f", best_ratio);
    return best;
  }

  std::optional<Eigen::Isometry3d> align(
    const PointCloud & cloud, const std::optional<Eigen::Isometry3d> & previous)
  {
    const auto source = small_gicp::preprocess_points(
      cloud, voxel_, neighbors_, settings_.num_threads).first;
    if (source->size() < min_points()) {
      return std::nullopt;
    }
    Eigen::Isometry3d seed = Eigen::Isometry3d::Identity();
    if (!previous && hint_seed_) {
      return align_from_hint(*source, *hint_seed_);
    }
    if (previous) {
      seed = *previous;
    } else {
      matcher_->reset();
      const auto coarse = matcher_->estimate(kiss_points(*source), kiss_target_);
      const auto inliers = matcher_->getNumFinalInliers();
      if (!coarse.valid || inliers < static_cast<size_t>(min_inliers_)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "KISS-Matcher rejected: valid=%d inliers=%zu (need %d), source=%zu pts. "
          "Try smaller kiss_voxel_size / kiss_min_inliers, or give /initialpose",
          coarse.valid, inliers, min_inliers_, source->size());
        return std::nullopt;
      }
      seed.linear() = coarse.rotation;
      seed.translation() = coarse.translation;
      if (!seed.matrix().allFinite()) {
        return std::nullopt;
      }
    }
    const auto result = small_gicp::align(*target_, *source, *target_tree_, seed, settings_);
    const auto & pose = result.T_target_source;
    if (!result.converged || !pose.matrix().allFinite() || !std::isfinite(result.error)) {
      return std::nullopt;
    }
    size_t close = 0;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const auto & point : source->points) {
      size_t index = 0;
      double distance = 0.0;
      if (target_tree_->nearest_neighbor_search(pose.matrix() * point, &index, &distance) &&
        distance <= validation_distance_ * validation_distance_)
      {
        ++close;
      }
      center += point.head<3>();
    }
    const double ratio = static_cast<double>(close) / source->size();
    last_overlap_ = ratio;
    if (close < min_points() || ratio < overlap_) {
      if (!previous) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "GICP verification rejected: overlap=%.2f (need %.2f) at x=%.2f y=%.2f",
          ratio, overlap_, pose.translation().x(), pose.translation().y());
      }
      return std::nullopt;
    }
    center /= source->size();
    if (previous && ((pose * center - seed * center).norm() > max_shift_ ||
      Eigen::AngleAxisd(seed.rotation().transpose() * pose.rotation()).angle() > max_angle_))
    {
      return std::nullopt;
    }
    return pose;
  }

  std::string base_frame_;
  double voxel_, overlap_, validation_distance_, max_shift_, max_angle_;
  int neighbors_, min_inliers_, global_scans_, tracking_scans_, max_failures_;
  std::chrono::duration<double> timeout_, cooldown_;
  small_gicp::RegistrationSetting settings_;
  PointCloud::Ptr target_;
  std::shared_ptr<KdTree> target_tree_;
  std::unique_ptr<kiss_matcher::KISSMatcher> matcher_;
  std::vector<Eigen::Vector3f> kiss_target_;

  std::mutex mutex_;
  std::deque<BufferedScan> scans_;
  size_t sequence_ = 0, processed_sequence_ = 0, scan_epoch_ = 0;
  int failures_ = 0;
  std::optional<Eigen::Isometry3d> map_from_odom_;      // 跟踪状态（失定位时清空）
  std::optional<Eigen::Isometry3d> tf_map_from_odom_;   // TF 发布用（失定位时保持）
  std::optional<Eigen::Isometry3d> map_from_base_hint_, hint_seed_, last_odom_from_base_;
  std::vector<double> hint_yaw_offsets_;
  double last_overlap_ = 0.0;
  Eigen::Vector3d hint_pivot_ = Eigen::Vector3d::Zero();
  std::optional<Eigen::Isometry3d> dr_map_from_odom_;
  Clock::time_point dr_start_{}, last_dr_attempt_{};
  Eigen::Vector3d dr_start_odom_ = Eigen::Vector3d::Zero();
  double dr_timeout_ = 60.0, dr_distance_ = 15.0, tf_smoothing_ = 0.3;
  std::chrono::duration<double> dr_retry_{0.5};
  std::string loc_state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initialpose_sub_;
  bool hold_tf_when_lost_ = true, planar_ = false;
  double tf_future_offset_ = 0.0;
  std::optional<BufferedScan> accepted_scan_;
  std::optional<bool> ready_;
  Clock::time_point last_global_attempt_{}, last_pose_{};
  tf2_ros::TransformBroadcaster broadcaster_;
  RobotPath robot_path_;
  rclcpp::CallbackGroup::SharedPtr worker_;
  rclcpp::TimerBase::SharedPtr match_timer_, status_timer_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<Twist>::SharedPtr velocity_pub_;
  rclcpp::Publisher<Scan>::SharedPtr map_pub_;
  rclcpp::Subscription<Twist>::SharedPtr velocity_sub_;
};
}  // namespace rs_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    auto node = std::make_shared<rs_localization::Relocalization>();
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & ex) {
    RCLCPP_FATAL(rclcpp::get_logger("relocalization"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
