#include "frames.hpp"
#include "robot_path.hpp"
#include "local_registration.hpp"
#include "map_odom_eskf.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <iomanip>
#include <thread>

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
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <rs_interfaces/msg/localization_status.hpp>
#include <rs_interfaces/srv/calibrate_voxel.hpp>
#include <rs_interfaces/srv/get_scan_points.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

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
    const bool kiss_quatro = declare_parameter("kiss_use_quatro", true);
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
    // 同时以递推位姿为初值做局部 GICP 重新匹配；只要 LIO 还在递推就一直 DR（无时长/距离截止），
    // odom 停流（FAST-LIO 崩溃）才判 LOST 并交给上层恢复
    // 跟踪中 map->odom 每次修正只走一部分（低通），避免 GICP 小跳变让控制器看到路径来回横移
    tf_smoothing_ = declare_parameter("tf_smoothing", 0.3);
    // ---- 低占用率（RK3588）----
    //   mode: continuous = 每 250 ms 配准（原行为）
    //         scheduled  = 方案 3：按距离/角度/时间触发，LIO 递推做初值，局部子图
    //         init_only  = 方案 1：只在初始化（或手动 /relocalization/correct、/initialpose）时配准
    mode_ = declare_parameter("mode", std::string("scheduled"));
    if (mode_ != "continuous" && mode_ != "scheduled" && mode_ != "init_only") {
      throw std::invalid_argument("mode must be continuous | scheduled | init_only");
    }
    settings_.max_iterations = declare_parameter("gicp_max_iterations", 20);
    scan_voxel_ = declare_parameter("scan_voxel_size", 0.2);            // 每帧先降采样再拼接
    SchedulerParams sp;
    sp.min_interval = declare_parameter("schedule.min_interval", 0.5);
    sp.max_interval = declare_parameter("schedule.max_interval", 3.0);
    sp.distance = declare_parameter("schedule.distance", 0.8);
    sp.angle = declare_parameter("schedule.angle", 0.35);
    sp.retry = declare_parameter("schedule.retry", 0.5);
    scheduler_ = RegistrationScheduler(sp);
    unverified_time_ = declare_parameter("schedule.max_unverified_time", 30.0);
    sched_smoothing_ = declare_parameter("schedule.tf_smoothing", 0.7);

    // ---- map→odom ESKF（替代固定 α 低通）----
    // 全部参数可运行时通过 localization.yaml 的 eskf.* 调整；
    // eskf.enabled=false 时完全回退到原固定 α 行为（安全回滚开关）。
    MapOdomESKF::Config ec;
    ec.enabled = declare_parameter("eskf.enabled", true);
    ec.sigma_q_xy = declare_parameter("eskf.sigma_q_xy", ec.sigma_q_xy);
    ec.sigma_q_yaw = declare_parameter("eskf.sigma_q_yaw", ec.sigma_q_yaw);
    ec.sigma_q_yaw_rot = declare_parameter("eskf.sigma_q_yaw_rot", ec.sigma_q_yaw_rot);
    ec.sigma_r_x = declare_parameter("eskf.sigma_r_x", ec.sigma_r_x);
    ec.sigma_r_y = declare_parameter("eskf.sigma_r_y", ec.sigma_r_y);
    ec.sigma_r_yaw = declare_parameter("eskf.sigma_r_yaw", ec.sigma_r_yaw);
    ec.correlation_inflation = declare_parameter("eskf.correlation_inflation", ec.correlation_inflation);
    ec.max_condition = declare_parameter("eskf.max_condition", ec.max_condition);
    ec.mahalanobis_gate = declare_parameter("eskf.mahalanobis_gate", ec.mahalanobis_gate);
    ec.rate_limit_xy = declare_parameter("eskf.rate_limit_xy", ec.rate_limit_xy);
    ec.rate_limit_yaw = declare_parameter("eskf.rate_limit_yaw", ec.rate_limit_yaw);
    ec.confirm_count = declare_parameter("eskf.confirm_count", ec.confirm_count);
    ec.confirm_sigma = declare_parameter("eskf.confirm_sigma", ec.confirm_sigma);
    ec.max_step_distance = declare_parameter("eskf.max_step_distance", ec.max_step_distance);
    ec.log_stats = declare_parameter("eskf.log_stats", false);
    if (!(ec.sigma_q_xy > 0 && ec.sigma_q_yaw > 0 && ec.sigma_q_yaw_rot >= 0 &&
      ec.sigma_r_x > 0 && ec.sigma_r_y > 0 && ec.sigma_r_yaw > 0 &&
      ec.correlation_inflation >= 1 && ec.mahalanobis_gate > 0 &&
      ec.rate_limit_xy > 0 && ec.rate_limit_yaw > 0 && ec.confirm_count >= 1 &&
      ec.max_step_distance > 0))
    {
      throw std::invalid_argument("Invalid eskf.* parameters");
    }
    eskf_cfg_ = ec;
    eskf_.configure(ec);
    if (ec.enabled) {
      RCLCPP_INFO(get_logger(), "map->odom ESKF enabled: q_xy=%.4f m/m r_y=%.4f m gate=%.2f slew=%.2f m/s",
        ec.sigma_q_xy, ec.sigma_r_y, ec.mahalanobis_gate, ec.rate_limit_xy);
    }

    // 2026-12-18：取消 DR 的 60s/15m 截止——只要 FAST-LIO 里程计还在刷新就一直递推。
    // 这个参数现在只决定 DEAD_RECKONING 置信度衰减到下限 60 的展示时间，不再判定位丢失。
    dr_conf_decay_s_ = declare_parameter("dead_reckoning.confidence_decay_s", 60.0);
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
    kiss_voxel_ = kiss_voxel;
    kiss_quatro_ = kiss_quatro;
    PointCloud map_points;
    append_points(map, map_points);
    map_cloud_ = map_points;           // 标定期只读的原始点云缓存（避免每档重复转换 500 万点）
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
    kiss_matcher::KISSMatcherConfig kiss_config(static_cast<float>(kiss_voxel));
    kiss_config.use_quatro_ = kiss_quatro;
    matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(kiss_config);
    RCLCPP_INFO(get_logger(), "Loaded prior map with %zu GICP points", target_->size());
    RCLCPP_INFO(get_logger(), "relocalization mode=%s planar=0 submap=0 quatro=%d threads=%d",
      mode_.c_str(), kiss_quatro ? 1 : 0, settings_.num_threads);
    map_pub_ = create_publisher<Scan>("global_map_cloud", rclcpp::QoS(1).reliable().transient_local());
    Scan map_message;
    pcl::toROSMsg(map, map_message);
    map_message.header.frame_id = "map";
    map_pub_->publish(std::move(map_message));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("global_pose", 10);
    // 手动 /initialpose 的 hint 配准连续失败信号（latched）：App 桥据此立即返回失败、
    // 提示重新选点，而不是等满 60s 或让同一个错误 hint 反复重试。收到新 initialpose 时
    // 先发 false 清掉上一轮的失败标志；连续失败达阈值后发 true 并放弃该 hint。
    hint_failed_pub_ = create_publisher<std_msgs::msg::Bool>("localization/hint_failed",
      rclcpp::QoS(1).reliable().transient_local());
    publish_hint_failed_ = [this](bool failed) {
      std_msgs::msg::Bool m;
      m.data = failed;
      hint_failed_pub_->publish(m);
    };
    max_hint_failures_ = static_cast<size_t>(
      declare_parameter("initial_pose.max_failures", 2));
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
    status_pub_ = create_publisher<rs_interfaces::msg::LocalizationStatus>("localization/status",
      rclcpp::QoS(1).reliable().transient_local());
    set_ready(false);
    publish_state("INITIALIZING");
    publish_confidence();
    scan_sub_ = create_subscription<Scan>("registered_scan", rclcpp::SensorDataQoS(),
      [this](Scan::ConstSharedPtr message) { receive_scan(message); });
    correct_srv_ = create_service<std_srvs::srv::Trigger>("relocalization/correct",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        force_check_ = true;                      // 下一个周期做一次局部配准（init_only 模式手动校正）
        res->success = true;
        res->message = "one local registration scheduled";
      });
    // 自动标定 service：独立回调组，避免几十秒的标定阻塞 scan/odom 回调。
    // 标定全程只读 scans_/地图快照，用局部 KISS matcher 评估，不碰主定位状态。
    calib_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    calib_srv_ = create_service<rs_interfaces::srv::CalibrateVoxel>("relocalization/calibrate_voxel",
      [this](const rs_interfaces::srv::CalibrateVoxel::Request::SharedPtr req,
             rs_interfaces::srv::CalibrateVoxel::Response::SharedPtr res) {
        calibrate_voxel(req, res);
      }, rmw_qos_profile_services_default, calib_group_);
    initialpose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 1,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped & message) {
        Eigen::Isometry3d hint;
        tf2::fromMsg(message.pose.pose, hint);
        std::lock_guard<std::mutex> lock(mutex_);
        map_from_base_hint_ = hint;
        hint_failures_ = 0;              // 新一轮手动定位：清零连续失败计数
        hint_gave_up_ = false;
        publish_hint_failed_(false); // 清掉上一轮可能残留的失败标志（latched）
        map_from_odom_.reset();          // 人工给定位姿：放弃当前跟踪，立即重新配准
        dr_map_from_odom_.reset();
        eskf_.invalidate();              // ESKF 同步重置，避免旧 map→odom 污染新定位
        scheduler_.reset();
        last_global_attempt_ = Clock::time_point{};
        set_ready(false);
        publish_state("INITIALIZING");   // 让 App 立即看到"重新定位中"，而非上一轮的遗留状态
        RCLCPP_INFO(get_logger(), "Received /initialpose x=%.2f y=%.2f yaw=%.2f: "
          "tracking reset, re-registering from hint",
          hint.translation().x(), hint.translation().y(),
          std::atan2(hint.linear()(1, 0), hint.linear()(0, 0)));
      });
    // App 点云对齐取点 service：按需计算，无请求时零发布、零采样（省 RK3588 算力）。
    // 独立回调组，避免请求处理阻塞 scan/odom 回调与 250ms 配准定时器。
    scan_points_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    scan_points_srv_ = create_service<rs_interfaces::srv::GetScanPoints>(
      "relocalization/get_scan_points",
      [this](const rs_interfaces::srv::GetScanPoints::Request::SharedPtr req,
             rs_interfaces::srv::GetScanPoints::Response::SharedPtr res) {
        get_scan_points(req, res);
      }, rmw_qos_profile_services_default, scan_points_group_);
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
      publish_confidence();   // DEAD_RECKONING 下按时间衰减，这里负责按 10Hz 把衰减值发出去
      if (eskf_cfg_.log_stats && eskf_.enabled()) {
        if (!last_eskf_log_ || std::chrono::duration<double>(now - *last_eskf_log_).count() > 5.0) {
          last_eskf_log_ = now;
          const auto & st = eskf_.stats();
          RCLCPP_INFO(get_logger(), "ESKF stats accepted=%zu rejected=%zu rate_rejected=%zu "
            "confirmed=%zu nis=%.2f", st.accepted, st.rejected, st.rate_rejected,
            st.confirmed, st.last_nis);
        }
      }
    });
  }

private:
  struct BufferedScan
  {
    Scan::ConstSharedPtr msg;                 // 原始消息：只有被选中配准时才转换（省 CPU）
    rclcpp::Time stamp;
    Clock::time_point received;
    size_t sequence;
    std::optional<Eigen::Isometry3d> odom_at_scan;  // 接收该帧时的 odom 位姿（调度器时间对齐用）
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

  // 跟踪有效期：continuous = tracking_timeout；scheduled = 两次配准之间允许纯 LIO 递推的最长时间；
  // init_only = 无限（全靠 LIO）
  double track_timeout() const
  {
    if (mode_ == "continuous") {
      return timeout_.count();
    }
    if (mode_ == "scheduled") {
      return unverified_time_;
    }
    return std::numeric_limits<double>::infinity();
  }

  bool is_tracking(Clock::time_point now) const
  {
    return map_from_odom_ && std::chrono::duration<double>(now - accepted_scan_->received).count() <= track_timeout();
  }

  static double seconds(Clock::time_point t)
  {
    return std::chrono::duration<double>(t.time_since_epoch()).count();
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

  void receive_scan(const Scan::ConstSharedPtr & message)
  {
    if (message->header.frame_id != "odom" || message->data.empty()) {
      return;
    }
    const rclcpp::Time stamp(message->header.stamp);
    if (stamp.nanoseconds() == 0) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scans_.empty() && stamp < scans_.back().stamp) {
      scans_.clear();
      map_from_odom_.reset();
      dr_map_from_odom_.reset();
      tf_map_from_odom_.reset();   // 时间回跳（bag 循环 / LIO 重启）：旧 map->odom 不再有效
      eskf_.invalidate();
      scheduler_.reset();
      ++scan_epoch_;
      set_ready(false);
    }
    scans_.push_back({message, stamp, Clock::now(), ++sequence_, last_odom_from_base_});
    if (scans_.size() > static_cast<size_t>(global_scans_)) {
      scans_.pop_front();
    }
  }

  PointCloud convert(const Scan & message) const
  {
    XYZ cloud;
    pcl::fromROSMsg(message, cloud);
    PointCloud points;
    append_points(cloud, points);
    if (scan_voxel_ > 0.0 && !points.empty()) {
      return *small_gicp::voxelgrid_sampling(points, scan_voxel_);
    }
    return points;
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
    publish_confidence();
  }

  // confidence 换算（见 rs_interfaces/msg/LocalizationStatus.msg 注释）：
  //   TRACKING：按 overlap 线性映射到 90~100，刚达到 min_overlap（刚通过验证）= 90，
  //             overlap=1.0 时 = 100。没有默认 100% 这种说法——只要在跟踪，就是这个区间里的一个数。
  //   DEAD_RECKONING：以进入推退时冷冻的 confidence 为基准，按推退时间向 60 线性衰减，
  //                   衰减到 dr_conf_decay_s_ 时恰好是 60（展示用下限；DR 本身不再超时丢失）。
  //   INITIALIZING / LOST：confidence = 0。
  float compute_confidence() const
  {
    if (loc_state_ == "TRACKING") {
      const double span = std::max(1e-6, 1.0 - overlap_);
      const double frac = std::clamp((last_overlap_ - overlap_) / span, 0.0, 1.0);
      return static_cast<float>(90.0 + frac * 10.0);
    }
    if (loc_state_ == "DEAD_RECKONING") {
      const double dt = std::chrono::duration<double>(Clock::now() - dr_start_).count();
      const double frac = std::clamp(dt / std::max(1e-6, dr_conf_decay_s_), 0.0, 1.0);
      return static_cast<float>(dr_entry_confidence_ - frac * (dr_entry_confidence_ - 60.0));
    }
    return 0.0f;
  }

  void publish_confidence()
  {
    rs_interfaces::msg::LocalizationStatus m;
    m.header.stamp = get_clock()->now();
    m.header.frame_id = "map";
    m.state = loc_state_;
    m.ready = ready_.value_or(false);
    m.confidence = compute_confidence();
    m.overlap = static_cast<float>(last_overlap_);
    m.source = loc_state_ == "TRACKING" ? "gicp_tracking" :
      loc_state_ == "DEAD_RECKONING" ? "dead_reckoning" : "none";
    status_pub_->publish(m);
  }

  // 进入 LIO 递推（调用方持锁）
  void enter_dead_reckoning(const Eigen::Isometry3d & map_from_odom)
  {
    dr_map_from_odom_ = map_from_odom;
    dr_start_ = Clock::now();
    // dr_start_odom_ = last_odom_from_base_ ? last_odom_from_base_->translation() : Eigen::Vector3d::Zero();
    dr_start_odom_ = last_odom_from_base_ ? Eigen::Vector3d(last_odom_from_base_->translation()) : Eigen::Vector3d::Zero().eval();
    map_from_odom_.reset();
    last_dr_attempt_ = Clock::time_point{};
    dr_entry_confidence_ = compute_confidence();   // 进入推退前还是 TRACKING，此时算的是进入点的 confidence
    publish_state("DEAD_RECKONING");
    RCLCPP_WARN(get_logger(), "GICP tracking lost: LIO dead reckoning, re-matching around the last pose");
  }

  bool dead_reckoning_valid() const
  {
    // 2026-12-18：不再按 60s/15m 截止。只要还持有 DR 种子（FAST-LIO 仍在递推），
    // DR 就一直有效。LIO 是否还活着由 publish_pose 的 odom 驱动 + status_timer 的
    // last_pose_ 超时判定：odom 停流（FAST-LIO 崩溃）→ ready=false，交给上层恢复。
    return dr_map_from_odom_.has_value();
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
    const auto now = Clock::now();
    // ESKF 预测：按本 tick 的里程增量增长 P（车不动 P 不增长）。
    double ds = 0.0, dyaw = 0.0;
    if (last_odom_from_base_) {
      ds = (odom_from_base.translation() - last_odom_from_base_->translation()).head<2>().norm();
      const Eigen::Matrix3d dR = last_odom_from_base_->linear().transpose() * odom_from_base.linear();
      dyaw = std::atan2(dR(1, 0), dR(0, 0));
    }
    const double dt = std::chrono::duration<double>(now - last_odom_tick_).count();
    last_odom_tick_ = now;
    last_odom_from_base_ = odom_from_base;
    eskf_.predict(ds, dyaw);
    const auto eskf_out = eskf_.shape(dt);

    const bool tracking = is_tracking(now) &&
      std::abs((stamp - accepted_scan_->stamp).seconds()) <= track_timeout();
    // ESKF 启用时：发布值 = 最近一次配准的完整 6DOF 变换 × ESKF 限斜率修正量，
    // 保留 GICP 的 z/roll/pitch，只替换 x/y/yaw，且输出永不反馈回滤波器。
    const bool use_eskf = tracking && eskf_.enabled() && eskf_.initialized() && eskf_base_.has_value();
    Eigen::Isometry3d eskf_pub = Eigen::Isometry3d::Identity();
    if (use_eskf) {
      eskf_pub = eskfTransform(eskf_out);
    }

    // 1) TF：跟踪中用当前估计；失定位时保持最后一次有效值（LIO 递推），树不断开
    const Eigen::Isometry3d * tf_source = use_eskf ? &eskf_pub :
      (tracking ? (map_from_odom_ ? &*map_from_odom_ : nullptr) :
                  (tf_map_from_odom_ ? &*tf_map_from_odom_ : nullptr));
    if (tf_source && (tracking || (hold_tf_when_lost_ && !dead_reckoning_valid()))) {
      broadcaster_.sendTransform(stamped_transform(
          *tf_source, stamp + rclcpp::Duration::from_seconds(tf_future_offset_), "map", "odom"));
    }

    // 2) /global_pose：跟踪中用配准结果；递推中用保持的 map->odom × LIO 位姿。
    // 2026-12-18：DR 不再因时长/里程截止；走到这里说明既没在跟踪也没有 DR 种子
    // （LIO 停流或从未初始化），才是真正的 LOST。
    const bool dr = !tracking && dead_reckoning_valid();
    if (!tracking && !dr) {
      if (loc_state_ != "LOST") {
        publish_state("LOST");
        RCLCPP_ERROR(get_logger(), "Localization LOST: no tracking and no LIO dead-reckoning seed "
          "(FAST-LIO odom stalled or not yet initialized)");
      }
      set_ready(false);
      return;
    }
    if (tracking) {
      publish_state("TRACKING");
    }
    const Eigen::Isometry3d & map_from_odom = use_eskf ? eskf_pub :
      (tracking ? *map_from_odom_ : *dr_map_from_odom_);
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
    publish_confidence();   // TRACKING 下跟着每帧位姿更新 overlap 驱动的置信度
  }

  static Eigen::Isometry3d planarize(const Eigen::Isometry3d & transform)
  {
    const double yaw = std::atan2(transform.linear()(1, 0), transform.linear()(0, 0));
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    out.translation() << transform.translation().x(), transform.translation().y(), 0.0;
    return out;
  }

  // ESKF 输出 → 发布用 map→odom：在最近一次配准的完整 6DOF 基底上，
  // 叠加 x/y/yaw 的限斜率修正量（右扰动，odom 系），z/roll/pitch 保持 GICP 原值。
  Eigen::Isometry3d eskfTransform(const MapOdomESKF::Observation & out) const
  {
    Eigen::Isometry3d T = eskf_base_.value_or(Eigen::Isometry3d::Identity());
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    delta.linear() = Eigen::AngleAxisd(
      MapOdomESKF::wrap(out.yaw - eskf_base_yaw_), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    delta.translation() << out.x - eskf_base_x_, out.y - eskf_base_y_, 0.0;
    return T * delta;
  }

  void register_scan()
  {
    std::deque<BufferedScan> window;
    std::optional<Eigen::Isometry3d> previous;
    size_t epoch;
    Clock::time_point reg_start;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto now = Clock::now();
      reg_start = now;   // 配准开始时刻：帧新鲜度必须以它为准，见下方 early return
      if (map_from_odom_ && !is_tracking(now)) {
        enter_dead_reckoning(*map_from_odom_);
      }
      while (!scans_.empty() && now - scans_.front().received > timeout_) {
        scans_.pop_front();
      }
      previous = map_from_odom_;
      // 低占用率：已跟踪时只有调度器到期 / 手动校正才配准；init_only 跟踪后不再配准
      if (previous && mode_ != "continuous" && last_odom_from_base_) {
        const double t = seconds(now);
        const bool manual = force_check_.exchange(false);
        if (!manual && (mode_ == "init_only" || !scheduler_.due(t, *last_odom_from_base_))) {
          return;
        }
        if (manual) {
          scheduler_.reset();
        }
      }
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
      const auto pts = convert(*scan.msg);
      combined.points.insert(combined.points.end(), pts.points.begin(), pts.points.end());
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
    // 帧新鲜度必须用配准开始时刻判断：整图 6DOF GICP 单次可耗时 1~3s，若用完成
    // 时刻 Clock::now() 会把配准自身耗时算进帧年龄，> tracking_timeout 时把已经
    // 成功的 candidate 丢弃——hint 不清除、map_from_odom_ 不赋值，表现为反复
    // "Aligned from pose hint" 却始终进不了 tracking。epoch 变化仍需丢弃（时间回跳）。
    if (epoch != scan_epoch_ || reg_start - latest.received > timeout_)
    {
      return;
    }
    if (candidate && !previous) {
      map_from_base_hint_.reset();       // 提示只用于本次初始化
      hint_seed_.reset();
      hint_failures_ = 0;
      if (hint_gave_up_) {
        hint_gave_up_ = false;
        publish_hint_failed_(false); // 已放弃后若又配准成功，清掉失败标志
      }
      if (dr_map_from_odom_) {
        RCLCPP_INFO(get_logger(), "Re-matched during dead reckoning, back to tracking");
      }
      dr_map_from_odom_.reset();
    }
    if (candidate) {
      if (planar_) {
        *candidate = planarize(*candidate);
      }
      if (eskf_.enabled()) {
        const double cand_yaw = std::atan2(candidate->linear()(1, 0), candidate->linear()(0, 0));
        MapOdomESKF::Observation obs;
        obs.x = candidate->translation().x();
        obs.y = candidate->translation().y();
        obs.yaw = cand_yaw;
        bool eskf_ok = false;
        if (!eskf_.initialized()) {
          // 首次初始化 / 重定位：直接 snap，不经过门限与限斜率。
          eskf_.reset(obs.x, obs.y, obs.yaw);
          eskf_ok = true;
        } else {
          Eigen::Matrix3d R = MapOdomESKF::covarianceFromInformation(last_information_, cand_yaw, eskf_cfg_);
          R = MapOdomESKF::inflateByQuality(
            R, last_overlap_, overlap_, last_kiss_inliers_, static_cast<size_t>(min_inliers_));
          obs.R = R;
          eskf_ok = eskf_.update(obs);
        }
        if (eskf_ok) {
          // 只把被接受的配准作为 ESKF 基底：被拒绝的坏匹配连 z/roll/pitch 都不能进 TF。
          // 以完整 6DOF 为基底，把其 x/y/yaw 对齐到 ESKF 滤波状态，后续只叠加限斜率修正量。
          eskf_base_ = *candidate;
          const auto st = eskf_.state();
          eskf_base_->translation().x() = st.x;
          eskf_base_->translation().y() = st.y;
          eskf_base_->linear() =
            Eigen::AngleAxisd(st.yaw - cand_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()
            * eskf_base_->linear();
          eskf_base_x_ = st.x;
          eskf_base_y_ = st.y;
          eskf_base_yaw_ = st.yaw;
          map_from_odom_ = eskfTransform(eskf_.output());
          tf_map_from_odom_ = map_from_odom_;
        }

        if (eskf_.suspect()) {
          const Eigen::Isometry3d last_valid = map_from_odom_.value_or(*candidate);
          enter_dead_reckoning(last_valid);
          tf_map_from_odom_ = last_valid;
          RCLCPP_WARN(get_logger(), "ESKF rejected %zu consecutive registrations: "
            "enter DEAD_RECKONING for global re-match", eskf_.consecutiveRejections());
        }
      } else {
        const double smooth = mode_ == "continuous" ? tf_smoothing_ : sched_smoothing_;
        if (previous && smooth > 0.0 && smooth < 1.0) {
          const double a = smooth;
          const Eigen::Vector3d t = (1 - a) * previous->translation() + a * candidate->translation();
          const Eigen::Quaterniond q = Eigen::Quaterniond(previous->linear()).slerp(a, Eigen::Quaterniond(candidate->linear()));
          candidate->linear() = q.toRotationMatrix();
          candidate->translation() = t;
        }
        map_from_odom_ = candidate;
        tf_map_from_odom_ = candidate;
      }
      accepted_scan_ = latest;
      failures_ = 0;
      // 调度器基线用「配准所用扫描帧」对应的 odom 位姿，而不是配准完成时刻的
      // 当前 odom —— 整图 GICP 可耗时 1~3 s，用后者会把运动量算进距离触发条件。
      if (latest.odom_at_scan) {
        scheduler_.success(seconds(Clock::now()), *latest.odom_at_scan);
      }
      if (!previous) {
        RCLCPP_INFO(get_logger(), "KISS-Matcher initialization verified by small_gicp");
        // 标定用结构化日志：inliers 数 / 重叠率 / KISS 粗配准内点数 / 源点数 / 体素
        // 格式稳定，供 voxeltune 解析（CALIB_INIT 前缀）。只在全局初始化成功时打印一次。
        RCLCPP_INFO(get_logger(), "CALIB_INIT voxel=%.3f kiss_inliers=%zu overlap=%.4f source=%zu",
          kiss_voxel_, last_kiss_inliers_, last_overlap_, last_source_pts_);
      }
    } else if (previous && ++failures_ >= max_failures_) {
      scheduler_.reset();
      enter_dead_reckoning(*previous);
    } else if (previous) {
      scheduler_.failure(seconds(Clock::now()));
    } else if (!previous && !dr_map_from_odom_) {
      // 手动 /initialpose 的 hint 初始化失败：累加连续失败次数。达到阈值就清除该 hint
      // 并 latched 发布 hint_failed=true —— 一方面让 App 桥立即返回"请重新手动匹配"，
      // 另一方面避免用同一个错误位姿反复重试（原来是 hint 不清、每 3~4s 重试一次共 15 次）。
      // 无 hint 的 KISS 全局失败不计数（map_from_base_hint_ 为空）。
      if (map_from_base_hint_ && hint_seed_) {
        ++hint_failures_;
        RCLCPP_WARN(get_logger(), "Manual hint alignment failed %zu/%zu",
          hint_failures_, max_hint_failures_);
        if (hint_failures_ >= max_hint_failures_ && !hint_gave_up_) {
          hint_gave_up_ = true;
          map_from_base_hint_.reset();
          hint_seed_.reset();
          publish_hint_failed_(true);
          RCLCPP_ERROR(get_logger(), "Manual hint alignment failed %zu times: giving up this pose "
            "hint and asking App to re-select the point", hint_failures_);
        }
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Waiting for valid global alignment");
    }
  }

  size_t count_inliers(const PointCloud & source, const Eigen::Isometry3d & T, const KdTree & tree) const
  {
    size_t close = 0;
    const double d2 = validation_distance_ * validation_distance_;
    for (const auto & point : source.points) {
      size_t index = 0;
      double distance = 0.0;
      if (tree.nearest_neighbor_search(T.matrix() * point, &index, &distance) && distance <= d2) {
        ++close;
      }
    }
    return close;
  }

  // 以提示位姿为中心，尝试若干 yaw 偏差，取重叠率最高且达标的结果
  std::optional<Eigen::Isometry3d> align_from_hint(const PointCloud & source, const Eigen::Isometry3d & seed)
  {
    std::optional<Eigen::Isometry3d> best;
    Eigen::Matrix<double, 6, 6> best_H = Eigen::Matrix<double, 6, 6>::Zero();
    double best_ratio = 0.0;
    for (const double dyaw : hint_yaw_offsets_) {
      Eigen::Isometry3d init = seed;
      // 绕机器人当前位置旋转：seed * odom_from_base 的位置不变
      const Eigen::Vector3d pivot = hint_pivot_;
      init.pretranslate(-pivot);
      init.prerotate(Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()));
      init.pretranslate(pivot);
      const auto result = align_gicp(*target_, *target_tree_, source, init, settings_);
      if (!result.converged || !result.T_target_source.matrix().allFinite()) {
        continue;
      }
      const size_t close = count_inliers(source, result.T_target_source, *target_tree_);
      const double ratio = static_cast<double>(close) / source.size();
      if (ratio > best_ratio) {
        best_ratio = ratio;
        best = result.T_target_source;
        best_H = result.H;
      }
    }
    last_information_ = best_H;
    last_overlap_ = best_ratio;
    if (!best || best_ratio < overlap_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "Hint alignment rejected: best overlap=%.2f (need %.2f). Check the hint position/yaw", best_ratio, overlap_);
      return std::nullopt;
    }
    RCLCPP_INFO(get_logger(), "Aligned from pose hint, overlap=%.2f", best_ratio);
    return best;
  }

  // ---- 自动标定：用局部 matcher 在一次 scan 快照上评估某个 voxel 能否全局初始化 ----
  struct TrialResult
  {
    bool valid = false;       // KISS coarse.valid
    size_t inliers = 0;       // KISS 最终内点数
    double overlap = 0.0;     // small_gicp 验证后的重叠率
    double init_s = 0.0;      // 本次估计耗时（秒）
    size_t source_pts = 0;
  };

  // 对一份合并扫描做单次 KISS 粗配准 + small_gicp 验证，返回可解析的指标。
  // 不触碰成员 matcher_/状态，纯函数式评估，供标定多次独立调用。
  TrialResult evaluate_once(const PointCloud & combined, double voxel, bool apply_quatro) const
  {
    TrialResult out;
    const auto source = small_gicp::preprocess_points(
      combined, voxel_, neighbors_, settings_.num_threads).first;
    out.source_pts = source->size();
    if (source->size() < min_points()) {
      return out;
    }
    // 按候选体素重建 KISS target（与构造函数同源：voxel*0.5 预采样）
    const auto sampled = small_gicp::voxelgrid_sampling(map_cloud_, voxel * 0.5);
    if (sampled->size() < min_points()) {
      return out;
    }
    kiss_matcher::KISSMatcherConfig cfg(static_cast<float>(voxel));
    cfg.use_quatro_ = apply_quatro;
    kiss_matcher::KISSMatcher matcher(cfg);
    matcher.reset();
    const auto t0 = Clock::now();
    const auto coarse = matcher.estimate(kiss_points(*source), kiss_points(*sampled));
    out.inliers = matcher.getNumFinalInliers();
    out.valid = coarse.valid;
    out.init_s = std::chrono::duration<double>(Clock::now() - t0).count();
    if (!coarse.valid || out.inliers < static_cast<size_t>(min_inliers_) ||
      !coarse.rotation.allFinite() || !coarse.translation.allFinite())
    {
      return out;
    }
    // 用协方差版 GICP 目标图验证，取重叠率
    Eigen::Isometry3d seed = Eigen::Isometry3d::Identity();
    seed.linear() = coarse.rotation;
    seed.translation() = coarse.translation;
    const auto result = align_gicp(*target_, *target_tree_, *source, seed, settings_);
    if (!result.converged || !result.T_target_source.matrix().allFinite()) {
      return out;
    }
    const size_t close = count_inliers(*source, result.T_target_source, *target_tree_);
    out.overlap = static_cast<double>(close) / source->size();
    out.init_s = std::chrono::duration<double>(Clock::now() - t0).count();
    return out;
  }

  // 合并 scan 窗口为一份点云（与 register_scan 的拼接逻辑一致）
  PointCloud merge_window(const std::vector<Scan::ConstSharedPtr> & window) const
  {
    PointCloud combined;
    for (const auto & message : window) {
      const auto pts = convert(*message);
      combined.points.insert(combined.points.end(), pts.points.begin(), pts.points.end());
    }
    return combined;
  }

  void calibrate_voxel(const rs_interfaces::srv::CalibrateVoxel::Request::SharedPtr req,
    rs_interfaces::srv::CalibrateVoxel::Response::SharedPtr res)
  {
    using RS = rs_interfaces::srv::CalibrateVoxel;
    res->success = false;
    res->best_voxel = 0.0f;
    RCLCPP_INFO(get_logger(), "CALIB_ENTER vmin=%.2f vmax=%.2f cand=%d trials=%d",
      static_cast<double>(req->voxel_min), static_cast<double>(req->voxel_max),
      req->candidates, req->trials);

    // 参数收敛：下界保护（源码 voxel<5e-3 抛异常），上界 5*v 别超过合理结构尺度
    const double v_min = std::max(0.02, static_cast<double>(req->voxel_min));
    const double v_max = std::min(5.0, std::max(v_min + 0.01, static_cast<double>(req->voxel_max)));
    const int candidates = std::clamp(req->candidates, 3, 16);
    const int trials = std::clamp(req->trials, 1, 10);
    const double interval = std::clamp(static_cast<double>(req->trial_interval), 0.0, 5.0);
    const bool apply_quatro = kiss_quatro_;

    // 取 scan 快照：标定期间只用它，不随实时流变化，保证各档公平对比同一批扫描
    std::vector<Scan::ConstSharedPtr> window;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & scan : scans_) {
        window.push_back(scan.msg);
      }
    }
    if (window.size() < static_cast<size_t>(std::min(global_scans_, 4))) {
      res->message = "not enough buffered scans for calibration; wait for /registered_scan";
      return;
    }
    const auto combined = merge_window(window);
    if (combined.size() < min_points()) {
      res->message = "buffered scans contain too few points";
      return;
    }

    // 对数网格候选
    std::vector<double> voxels;
    const double lo = std::log(v_min), hi = std::log(v_max);
    for (int i = 0; i < candidates; ++i) {
      voxels.push_back(std::exp(lo + (hi - lo) * static_cast<double>(i) / (candidates - 1)));
    }

    struct Summary
    {
      double voxel = 0.0, pass_rate = 0.0, mean_init_s = 0.0, mean_inliers = 0.0, mean_overlap = 0.0;
      size_t source_pts = 0;
    };
    std::vector<Summary> summaries;
    std::mt19937 rng(20261217);   // 固定种子：同一批扫描的对比可复现

    const int total = static_cast<int>(voxels.size()) * trials;
    RCLCPP_INFO(get_logger(), "CALIB_START voxels=%d trials=%d scans=%zu points=%zu",
      static_cast<int>(voxels.size()), trials, window.size(), combined.size());
    int done = 0;
    for (const double v : voxels) {
      Summary s;
      s.voxel = v;
      size_t passes = 0, inlier_sum = 0, src_sum = 0;
      double time_sum = 0.0, overlap_sum = 0.0;
      for (int t = 0; t < trials; ++t) {
        if (interval > 0.0 && t > 0) {
          std::this_thread::sleep_for(std::chrono::duration<double>(interval));
        }
        // trial 扰动：对合并点云做轻微随机抽稀，制造独立样本（固定种子）
        PointCloud trial_cloud;
        trial_cloud.points.reserve(combined.size());
        for (const auto & p : combined.points) {
          if ((rng() % 100) < 90) {trial_cloud.points.push_back(p);}
        }
        if (trial_cloud.size() < min_points()) {
          trial_cloud = combined;
        }
        const auto r = evaluate_once(trial_cloud, v, apply_quatro);
        const bool pass = r.valid && r.inliers >= static_cast<size_t>(min_inliers_) &&
          r.overlap >= overlap_ && r.source_pts >= min_points();
        if (pass) {++passes;}
        inlier_sum += r.inliers;
        src_sum += r.source_pts;
        time_sum += r.init_s;
        overlap_sum += r.overlap;
        ++done;
        RCLCPP_INFO(get_logger(), "CALIB_TRIAL %d/%d voxel=%.3f pass=%d inliers=%zu overlap=%.3f t=%.2fs",
          done, total, v, pass ? 1 : 0, r.inliers, r.overlap, r.init_s);
      }
      s.pass_rate = static_cast<double>(passes) / trials;
      s.mean_inliers = static_cast<double>(inlier_sum) / trials;
      s.mean_init_s = time_sum / trials;
      s.mean_overlap = overlap_sum / trials;
      s.source_pts = src_sum / trials;
      summaries.push_back(s);
    }

    // 打分：成功率优先；同成功率下取最小 v（保细节），再取收敛快
    // score = pass_rate - 小体素奖励(极小) - 时间惩罚(极小)
    auto score = [&](const Summary & s) {
      const double detail_bonus = 0.02 * (1.0 - (s.voxel - v_min) / (v_max - v_min));
      const double time_pen = 0.01 * std::min(1.0, s.mean_init_s / 3.0);
      return s.pass_rate + detail_bonus - time_pen;
    };
    const auto best = std::max_element(summaries.begin(), summaries.end(),
      [&](const Summary & a, const Summary & b) {return score(a) < score(b);});
    const double best_v = best->voxel;

    // 判定：最高成功率必须 >= 0.5，否则本批扫描下无可用体素
    if (best->pass_rate < 0.5) {
      std::ostringstream oss;
      oss << "no voxel reached 50% success on this scan batch; best v=" << std::fixed
          << std::setprecision(3) << best_v << " pass=" << best->pass_rate;
      res->message = oss.str();
      res->best_voxel = static_cast<float>(best_v);
      // report 仍返回，方便人工分析
    } else {
      res->success = true;
      res->best_voxel = static_cast<float>(best_v);
      std::ostringstream oss;
      oss << "recommended voxel=" << std::fixed << std::setprecision(3) << best_v
          << " (pass=" << best->pass_rate << ", overlap=" << best->mean_overlap << ")";
      res->message = oss.str();
      if (req->apply_best) {
        apply_voxel(best_v);
        oss << "; applied to running node";
        res->message = oss.str();
      }
    }

    // JSON 报告（逐档统计，供 app 展示/人工复核）
    std::ostringstream j;
    j << "{\"voxels\":[";
    for (size_t i = 0; i < summaries.size(); ++i) {
      const auto & s = summaries[i];
      if (i) {j << ',';}
      j << "{\"voxel\":" << std::fixed << std::setprecision(3) << s.voxel
        << ",\"pass_rate\":" << std::setprecision(3) << s.pass_rate
        << ",\"mean_init_s\":" << std::setprecision(3) << s.mean_init_s
        << ",\"mean_inliers\":" << std::setprecision(1) << s.mean_inliers
        << ",\"mean_overlap\":" << std::setprecision(4) << s.mean_overlap
        << ",\"source_pts\":" << s.source_pts << "}";
    }
    j << "],\"best\":" << std::fixed << std::setprecision(3) << best_v
      << ",\"success\":" << (res->success ? 1 : 0) << "}";
    res->report = j.str();
    RCLCPP_INFO(get_logger(), "CALIB_DONE best=%.3f success=%d report_bytes=%zu",
      best_v, res->success ? 1 : 0, res->report.size());
  }

  // 把标定得到的最优体素应用到正在运行的节点：重建 KISS target 与 matcher
  void apply_voxel(double voxel)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto sampled = small_gicp::voxelgrid_sampling(map_cloud_, voxel * 0.5);
    kiss_target_ = kiss_points(*sampled);
    kiss_matcher::KISSMatcherConfig cfg(static_cast<float>(voxel));
    cfg.use_quatro_ = kiss_quatro_;
    matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(cfg);
    kiss_voxel_ = voxel;
    map_from_odom_.reset();       // 参数变了，清掉旧跟踪让下次从头全局初始化
    dr_map_from_odom_.reset();
    scheduler_.reset();
    set_ready(false);
    last_global_attempt_ = Clock::time_point{};
    RCLCPP_INFO(get_logger(), "Applied calibrated kiss_voxel=%.3f; reset tracking", voxel);
  }

  // 供 App 点云对齐设置初始位姿：取最新一帧 FAST-LIO 扫描，变换到 base_link(底盘) 坐标系，
  // 均匀采样到最多 1000 个点，只保留二维 xy。纯按需计算——没有请求时零发布、零采样。
  //
  // 坐标系约定（与 App MapPickActivity.renderScan / LocalizationScanMatcher.score 一致）：
  //   /registered_scan 的点在 odom 系（lio_bridge 已把 camera_init 旋到 odom）；
  //   App 拿到点后套 center(x,y) + R(yaw)*p 投到 PGM(map) 系，再和栅格墙体打分，
  //   所以后端必须返回「以机器人为原点、x 朝前」的底盘系点，而不是已经投到 map 的点。
  //   用户选的 (center, yaw) 经 /initialpose(map→base) 发布，触发本节点重新配准。
  // 这样即使自动初始化失败（无 map→odom）也能给出可用点：odom→base 来自 FAST-LIO，
  // 与定位配准状态无关。
  void get_scan_points(
    const rs_interfaces::srv::GetScanPoints::Request::SharedPtr req,
    rs_interfaces::srv::GetScanPoints::Response::SharedPtr res)
  {
    res->success = false;
    res->count = 0;
    res->points.clear();
    res->frame = base_frame_;
    const int requested = req->max_points > 0 ? req->max_points : 1000;
    const size_t target = static_cast<size_t>(std::clamp(requested, 1, 1000));

    Scan::ConstSharedPtr scan;
    Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scans_.empty()) {
        res->message = "No registered scan buffered yet";
        return;
      }
      scan = scans_.back().msg;
      if (Clock::now() - scans_.back().received > std::chrono::seconds(3)) {
        res->message = "Latest scan is stale (>3s)";
        return;
      }
      // 用最新一帧 /odom 的 ^odom T_base 取逆得到 ^base T_odom：
      // 与配准状态无关，自动定位失败时依然可用。只用 yaw + 平面位移，避免地面颠簸的
      // roll/pitch/z 混进 App 的二维匹配。没有 odom 时退化为原样 odom 点并如实标注 frame。
      if (last_odom_from_base_) {
        odom_to_base = planarize(last_odom_from_base_->inverse());
        res->frame = base_frame_;
      } else {
        res->frame = "odom";
      }
    }

    const size_t total = static_cast<size_t>(scan->width) * scan->height;
    if (total == 0 || scan->data.empty()) {
      res->message = "Scan is empty";
      return;
    }
    const size_t step = std::max<size_t>(1, total / target);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> ix(*scan, "x"), iy(*scan, "y"), iz(*scan, "z");
      size_t seen = 0;
      for (; ix != ix.end(); ++ix, ++iy, ++iz) {
        const size_t index = seen++;
        if (index % step != 0) {
          continue;
        }
        if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) {
          continue;
        }
        // 只取二维 xy；旋到底盘系（App 会再用用户选的 center/yaw 投到 PGM）
        const Eigen::Vector3d p = odom_to_base * Eigen::Vector3d(*ix, *iy, *iz);
        if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
          continue;
        }
        res->points.push_back(static_cast<float>(p.x()));
        res->points.push_back(static_cast<float>(p.y()));
        if (res->points.size() / 2 >= target) {
          break;
        }
      }
    } catch (const std::exception & ex) {
      res->message = std::string("Cannot read scan points: ") + ex.what();
      res->points.clear();
      return;
    }
    res->count = res->points.size() / 2;
    res->success = res->count > 0;
    res->message = res->success ? "ok" : "No finite points in scan";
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
      last_kiss_inliers_ = inliers;
      last_source_pts_ = source->size();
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
    // 初始化和跟踪统一用整张先验地图、6 自由度 GICP
    const auto result = align_gicp(*target_, *target_tree_, *source, seed, settings_);
    const auto & pose = result.T_target_source;
    last_information_ = result.H;   // 供 ESKF 按 Hessian 退化方向自适应 R
    if (!result.converged || !pose.matrix().allFinite() || !std::isfinite(result.error)) {
      return std::nullopt;
    }
    const size_t close = count_inliers(*source, pose, *target_tree_);
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const auto & point : source->points) {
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
  // 标定观测：当前生效体素 + 最近一次 KISS 初始化指标（CALIB_INIT 日志用）
  double kiss_voxel_ = 0.5;
  bool kiss_quatro_ = false;
  size_t last_kiss_inliers_ = 0, last_source_pts_ = 0;
  PointCloud map_cloud_;              // 原地图点转换后的 small_gicp 点云（构造后不变，标定逐档复用）

  std::mutex mutex_;
  std::deque<BufferedScan> scans_;
  size_t sequence_ = 0, processed_sequence_ = 0, scan_epoch_ = 0;
  int failures_ = 0;
  std::optional<Eigen::Isometry3d> map_from_odom_;      // 跟踪状态（失定位时清空）
  std::optional<Eigen::Isometry3d> tf_map_from_odom_;   // TF 发布用（失定位时保持）
  std::optional<Eigen::Isometry3d> map_from_base_hint_, hint_seed_, last_odom_from_base_;
  std::vector<double> hint_yaw_offsets_;
  double last_overlap_ = 0.0;
  float dr_entry_confidence_ = 90.0f;
  Eigen::Vector3d hint_pivot_ = Eigen::Vector3d::Zero();
  std::optional<Eigen::Isometry3d> dr_map_from_odom_;
  Clock::time_point dr_start_{}, last_dr_attempt_{};
  Eigen::Vector3d dr_start_odom_ = Eigen::Vector3d::Zero();
  double dr_conf_decay_s_ = 60.0, tf_smoothing_ = 0.3;
  std::string mode_ = "scheduled";
  double scan_voxel_ = 0.2, unverified_time_ = 30.0, sched_smoothing_ = 0.7;
  RegistrationScheduler scheduler_;
  // ---- map→odom ESKF 状态 ----
  MapOdomESKF eskf_;
  MapOdomESKF::Config eskf_cfg_;
  Eigen::Matrix<double, 6, 6> last_information_ = Eigen::Matrix<double, 6, 6>::Zero();
  std::optional<Eigen::Isometry3d> eskf_base_;   // 最近一次配准的完整 6DOF 基底（x/y/yaw 已对齐 ESKF 状态）
  double eskf_base_x_ = 0.0, eskf_base_y_ = 0.0, eskf_base_yaw_ = 0.0;
  Clock::time_point last_odom_tick_{};
  std::optional<Clock::time_point> last_eskf_log_;
  std::atomic<bool> force_check_{false};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr correct_srv_;
  rclcpp::CallbackGroup::SharedPtr calib_group_;
  rclcpp::Service<rs_interfaces::srv::CalibrateVoxel>::SharedPtr calib_srv_;
  rclcpp::CallbackGroup::SharedPtr scan_points_group_;
  rclcpp::Service<rs_interfaces::srv::GetScanPoints>::SharedPtr scan_points_srv_;
  std::chrono::duration<double> dr_retry_{0.5};
  std::string loc_state_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<rs_interfaces::msg::LocalizationStatus>::SharedPtr status_pub_;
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
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hint_failed_pub_;
  std::function<void(bool)> publish_hint_failed_;
  size_t hint_failures_ = 0, max_hint_failures_ = 2;
  bool hint_gave_up_ = false;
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
    // 4 线程：scan/odom 回调、worker 配准、status 定时、calibration service 各占其一，标定不阻塞定位
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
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
