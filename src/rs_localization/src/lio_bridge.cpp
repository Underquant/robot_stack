#include "frames.hpp"
#include "robot_path.hpp"
#include "map_projection.hpp"

#include <optional>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_map_server/map_io.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/octree/octree_pointcloud_voxelcentroid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

namespace rs_localization
{
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Scan = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;
using Trigger = std_srvs::srv::Trigger;
namespace fs = std::filesystem;

class LioBridge : public rclcpp::Node
{
public:
  LioBridge()
  : Node("lio_bridge"),
    mapping_(declare_parameter("mapping", false)),
    // 常驻建图模式下与 loc 同启时置 false：map->odom 与 /global_pose 由定位节点负责，
    // 这里只保留里程计、配准点云和栅格地图累积（save_map 仍可用）。
    publish_global_pose_(declare_parameter("publish_global_pose", true)),
    publish_grid_(declare_parameter("publish_grid", true)),
    imu_frame_(declare_parameter("imu_frame", "imu_link")),
    base_frame_(declare_parameter("base_frame", "base_footprint")),
    odom_at_imu_(declare_parameter("odom_at_imu", false)),
    tf_buffer_(get_clock()), tf_listener_(tf_buffer_), broadcaster_(*this)
  {
    odom_pub_ = create_publisher<Odometry>("odom", 20);
    scan_pub_ = create_publisher<Scan>("registered_scan", rclcpp::SensorDataQoS());
    odom_sub_ = create_subscription<Odometry>("Odometry", rclcpp::SensorDataQoS(),
      [this](const Odometry & message) { receive_odometry(message); });
    scan_sub_ = create_subscription<Scan>("cloud_registered", rclcpp::SensorDataQoS(),
      [this](Scan::UniquePtr scan) { receive_scan(std::move(scan)); });
    if (mapping_) {
      const double voxel = declare_parameter("map_voxel_size", 0.10);
      if (!std::isfinite(voxel) || voxel <= 0.0) {
        throw std::invalid_argument("map_voxel_size must be positive");
      }
      map_ = std::make_unique<pcl::octree::OctreePointCloudVoxelCentroid<pcl::PointXYZ>>(voxel);
      map_path_ = declare_parameter("pcd_path", "map.pcd");
      output_dir_ = declare_parameter("export.directory", "maps");
      projection_.min_z = declare_parameter("projection.min_z", 0.15);
      projection_.max_z = declare_parameter("projection.max_z", 1.5);
      projection_.resolution = declare_parameter("projection.resolution", 0.05);
      projection_.outlier_radius = declare_parameter("projection.outlier_radius", 0.25);
      projection_.outlier_neighbors = declare_parameter("projection.outlier_neighbors", 0);
      projection_.ground_cell = declare_parameter("projection.ground_cell", 0.5);
      projection_.ground_window = declare_parameter("projection.ground_window", 2);
      projection_.ground_tolerance = declare_parameter("projection.ground_tolerance", 0.08);
      projection_.min_points = declare_parameter("projection.min_points", 3);
      projection_.min_cluster_cells = declare_parameter("projection.min_cluster_cells", 4);
      projection_.free_dilation = declare_parameter("projection.free_dilation", 1);
      const double preview_period = declare_parameter("preview_period", 5.0);
      if (!std::isfinite(preview_period) || preview_period < 0.0) {
        throw std::invalid_argument("preview_period must be finite and nonnegative");
      }
      const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
      if (publish_grid_) {
        grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", map_qos);
        cloud_pub_ = create_publisher<Scan>("global_map_cloud", map_qos);
      }
      if (preview_period > 0.0) {
        preview_timer_ = create_wall_timer(std::chrono::duration<double>(preview_period), [this] {
          if (map_dirty_) {
            map_dirty_ = false;
            try {
              publish_snapshot(snapshot());
            } catch (const std::exception & ex) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", ex.what());
            }
          }
        });
      }
      pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("global_pose", 10);
      robot_path_.emplace(*this);
      save_service_ = create_service<Trigger>("save_pcd",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          save_map(*response);
        });
      export_service_ = create_service<Trigger>("save_map",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          export_map(*response);
        });
    }
  }

private:
  void receive_odometry(const Odometry & message)
  {
    if (message.header.frame_id != "camera_init" || message.child_frame_id != "body") {
      return;
    }
    if (!ensure_extrinsic()) {
      return;
    }

    // FAST-LIO 位姿 = ^camera_init T_imu。camera_init 是首帧 IMU 位姿。
    // odom 定义为首帧 base_frame 位姿（REP-105）：^odom T_camera_init = ^base T_imu。
    Eigen::Isometry3d camera_init_from_imu;
    tf2::fromMsg(message.pose.pose, camera_init_from_imu);
    const Eigen::Isometry3d odom_from_base =
      odom_from_camera_init_ * camera_init_from_imu * base_from_imu_->inverse();
    const rclcpp::Time stamp(message.header.stamp);
    if (!odom_from_base.matrix().allFinite() || stamp.nanoseconds() == 0) {
      return;
    }
    Odometry odometry;
    odometry.header = message.header;
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose = tf2::toMsg(odom_from_base);
    odometry.pose.covariance = message.pose.covariance;
    if (previous_pose_) {
      const double dt = (stamp - previous_stamp_).seconds();
      if (dt > 0.0 && dt < 1.0) {
        const Eigen::Vector3d linear = odom_from_base.linear().transpose() *
          (odom_from_base.translation() - previous_pose_->translation()) / dt;
        const Eigen::AngleAxisd rotation(previous_pose_->linear().transpose() * odom_from_base.linear());
        const Eigen::Vector3d angular = rotation.axis() * (rotation.angle() / dt);
        tf2::toMsg(linear, odometry.twist.twist.linear);
        tf2::toMsg(angular, odometry.twist.twist.angular);
      }
    }
    previous_pose_ = odom_from_base;
    previous_stamp_ = stamp;
    broadcaster_.sendTransform(stamped_transform(odom_from_base, stamp, "odom", base_frame_));
    odom_pub_->publish(odometry);
    if (mapping_) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = odometry.header;
      pose.header.frame_id = "map";
      pose.pose = odometry.pose.pose;
      if (publish_global_pose_) {
        broadcaster_.sendTransform(stamped_transform(Eigen::Isometry3d::Identity(), stamp, "map", "odom"));
        pose_pub_->publish(pose);
      }
      robot_path_->append(pose);
    }
  }

  void receive_scan(Scan::UniquePtr scan)
  {
    if (scan->header.frame_id != "camera_init" || scan->data.empty() || !ensure_extrinsic()) {
      return;
    }
    // 点云从 camera_init 变换到 odom（odom_at_imu=true 时两者重合，跳过变换）
    if (!odom_from_camera_init_.matrix().isApprox(Eigen::Matrix4d::Identity())) {
      const Eigen::Matrix3f rotation = odom_from_camera_init_.linear().cast<float>();
      const Eigen::Vector3f translation = odom_from_camera_init_.translation().cast<float>();
      sensor_msgs::PointCloud2Iterator<float> x(*scan, "x"), y(*scan, "y"), z(*scan, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        const Eigen::Vector3f p = rotation * Eigen::Vector3f(*x, *y, *z) + translation;
        *x = p.x();
        *y = p.y();
        *z = p.z();
      }
    }
    scan->header.frame_id = "odom";
    if (mapping_) {
      auto cloud = pcl::make_shared<Cloud>();
      pcl::fromROSMsg(*scan, *cloud);
      map_->setInputCloud(cloud);
      map_->addPointsFromInputCloud();
      map_dirty_ = true;
    }
    scan_pub_->publish(std::move(scan));
  }

  bool ensure_extrinsic()
  {
    if (base_from_imu_) {
      return true;
    }
    try {
      base_from_imu_ = tf2::transformToEigen(
        tf_buffer_.lookupTransform(base_frame_, imu_frame_, tf2::TimePointZero));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Waiting for the rigid transform between base frame '%s' and IMU frame '%s'. "
        "Publish it on /tf_static and set imu_frame to the calibrated IMU frame. %s",
        base_frame_.c_str(), imu_frame_.c_str(), ex.what());
      return false;
    }
    odom_from_camera_init_ = odom_at_imu_ ? Eigen::Isometry3d::Identity() : *base_from_imu_;
    RCLCPP_INFO(get_logger(), "odom origin: %s", odom_at_imu_ ? "first IMU pose (legacy)" : "first base pose");
    return true;
  }

  Cloud snapshot() const
  {
    Cloud cloud;
    map_->getVoxelCentroids(cloud.points);
    if (cloud.empty()) {
      throw std::runtime_error("No mapped points are available");
    }
    cloud.width = cloud.points.size();
    cloud.height = 1;
    return cloud;
  }

  void save_map(Trigger::Response & response)
  {
    try {
      const auto cloud = snapshot();
      response.success = pcl::io::savePCDFileBinary(map_path_, cloud) == 0;
      response.message = response.success ? map_path_ : "PCD write failed";
    } catch (const std::exception & ex) {
      response.message = ex.what();
    }
  }

  nav_msgs::msg::OccupancyGrid project(const Cloud & cloud)
  {
    auto grid = projection::project(cloud, projection_);
    grid.header.stamp = now();
    grid.info.map_load_time = grid.header.stamp;
    return grid;
  }

  void publish_snapshot(const Cloud & cloud)
  {
    publish_snapshot(cloud, project(cloud));
  }

  void publish_snapshot(const Cloud & cloud, const nav_msgs::msg::OccupancyGrid & grid)
  {
    if (!publish_grid_ || !grid_pub_ || !cloud_pub_) {
      return;
    }
    Scan message;
    pcl::toROSMsg(cloud, message);
    message.header = grid.header;
    cloud_pub_->publish(message);
    grid_pub_->publish(grid);
  }

  void export_map(Trigger::Response & response)
  {
    fs::path staged;
    try {
      const auto cloud = snapshot();
      const auto grid = project(cloud);
      const auto time = std::chrono::system_clock::now();
      const auto seconds = std::chrono::time_point_cast<std::chrono::seconds>(time);
      const auto stamp = std::chrono::system_clock::to_time_t(seconds);
      std::tm local_time{};
      localtime_r(&stamp, &local_time);
      std::ostringstream name;
      name << std::put_time(&local_time, "map_%Y%m%d_%H%M%S") << '_' << std::setw(6)
           << std::setfill('0') << std::chrono::duration_cast<std::chrono::microseconds>(
        time - seconds).count();
      const auto directory = fs::absolute(output_dir_);
      fs::create_directories(directory);
      const auto final_dir = directory / name.str();
      const auto temp_dir = directory / ("." + name.str());
      if (fs::exists(final_dir) || !fs::create_directory(temp_dir)) {
        throw std::runtime_error("Map filename already exists. Retry the save");
      }
      staged = temp_dir;
      const auto stem = staged / name.str();
      nav2_map_server::SaveParameters params;
      params.map_file_name = stem.string();
      params.image_format = "pgm";
      params.free_thresh = 0.25;
      params.occupied_thresh = 0.65;
      if (pcl::io::savePCDFileBinary(stem.string() + ".pcd", cloud) != 0 ||
        !nav2_map_server::saveMapToFile(grid, params))
      {
        throw std::runtime_error("Failed to write PCD and occupancy map");
      }
      // Humble's map saver rounds negative origins down, which can shift the grid by a cell.
      const auto yaml_path = stem.string() + ".yaml";
      auto metadata = YAML::LoadFile(yaml_path);
      metadata["origin"][0] = grid.info.origin.position.x;
      metadata["origin"][1] = grid.info.origin.position.y;
      metadata["resolution"] = static_cast<double>(grid.info.resolution);
      YAML::Emitter yaml;
      yaml.SetDoublePrecision(std::numeric_limits<double>::max_digits10);
      yaml << metadata;
      std::ofstream file(yaml_path);
      file << yaml.c_str() << '\n';
      file.close();
      if (!yaml.good() || !file) {
        throw std::runtime_error("Failed to write precise map metadata");
      }
      fs::rename(staged, final_dir);
      staged.clear();
      response.success = true;
      response.message = (final_dir / (name.str() + ".yaml")).string();
      publish_snapshot(cloud, grid);
    } catch (const std::exception & ex) {
      std::error_code error;
      if (!staged.empty()) {
        fs::remove_all(staged, error);
      }
      response.message = ex.what();
    }
  }

  bool mapping_, publish_global_pose_, publish_grid_;
  std::string imu_frame_, base_frame_;
  bool odom_at_imu_;
  std::string map_path_;
  std::string output_dir_;
  projection::Projection projection_;
  bool map_dirty_ = false;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  std::optional<Eigen::Isometry3d> base_from_imu_, previous_pose_;
  Eigen::Isometry3d odom_from_camera_init_ = Eigen::Isometry3d::Identity();
  rclcpp::Time previous_stamp_;
  std::unique_ptr<pcl::octree::OctreePointCloudVoxelCentroid<pcl::PointXYZ>> map_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Scan>::SharedPtr scan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  std::optional<RobotPath> robot_path_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Service<Trigger>::SharedPtr save_service_, export_service_;
  rclcpp::TimerBase::SharedPtr preview_timer_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<Scan>::SharedPtr cloud_pub_;
};
}  // namespace rs_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rs_localization::LioBridge>());
  rclcpp::shutdown();
}
