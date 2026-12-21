// 两种前端共用点云预处理、关键帧、子地图和位姿发布。IESKF 直接接收点面观测。
// /lidar_odom 在首帧雷达坐标系中，/odom 在首帧底盘坐标系中。
// /ground_truth 只用来在终端里对照误差，不参与计算。
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <stdexcept>
#include <utility>
#include <vector>

#include "my_nav2_frontend/gyro_buffer.hpp"
#include "my_nav2_frontend/keyframe_submap.hpp"
#include "my_nav2_frontend/plane_matcher.hpp"
#include "my_nav2_interfaces/msg/mapping_keyframe.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pcl/common/transforms.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{

template<typename T>
T readPointField(const uint8_t * data, bool big_endian)
{
  const uint16_t one = 1;
  const bool host_big_endian = *reinterpret_cast<const uint8_t *>(&one) == 0;
  T value;
  if (host_big_endian == big_endian) {
    std::memcpy(&value, data, sizeof(T));
  } else {
    std::array<uint8_t, sizeof(T)> bytes;
    std::reverse_copy(data, data + sizeof(T), bytes.begin());
    std::memcpy(&value, bytes.data(), sizeof(T));
  }
  return value;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr finitePoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  std::vector<double> * out_rel_times = nullptr, const std::string & time_unit = "auto")
{
  const size_t total = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  cloud->reserve(total);
  if (out_rel_times) {
    out_rel_times->clear();
  }

  int off_x = -1, off_y = -1, off_z = -1, off_time = -1;
  uint8_t time_dtype = 0;
  for (const auto & f : msg.fields) {
    if (f.name == "x" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {off_x = static_cast<int>(f.offset);}
    else if (f.name == "y" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {off_y = static_cast<int>(f.offset);}
    else if (f.name == "z" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {off_z = static_cast<int>(f.offset);}
    else if ((f.name == "time" || f.name == "t" || f.name == "timestamp") &&
      (f.datatype == sensor_msgs::msg::PointField::FLOAT32 ||
       f.datatype == sensor_msgs::msg::PointField::FLOAT64 ||
       f.datatype == sensor_msgs::msg::PointField::UINT32))
    {
      off_time = static_cast<int>(f.offset);
      time_dtype = f.datatype;
    }
  }
  const auto fits = [&](int offset, size_t bytes) {
      return offset >= 0 && static_cast<size_t>(offset) + bytes <= msg.point_step;
    };
  if (msg.row_step < static_cast<size_t>(msg.width) * msg.point_step ||
    msg.data.size() < static_cast<size_t>(msg.height) * msg.row_step)
  {
    return cloud;
  }
  if (!fits(off_x, 4) || !fits(off_y, 4) || !fits(off_z, 4) || msg.point_step == 0)
  {
    pcl::PointCloud<pcl::PointXYZ> raw;
    pcl::fromROSMsg(msg, raw);
    for (const auto & point : raw.points) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        cloud->push_back(point);
      }
    }
    return cloud;
  }

  const bool read_time = out_rel_times &&
    fits(off_time, time_dtype == sensor_msgs::msg::PointField::FLOAT64 ? 8 : 4);
  // Units apply to the entire field. Per-value heuristics break offsets near zero.
  const double scale = time_unit == "ms" ? 1e-3 :
    (time_unit == "ns" || (time_unit == "auto" &&
    time_dtype == sensor_msgs::msg::PointField::UINT32) ? 1e-9 : 1.0);
  if (read_time) {
    out_rel_times->reserve(total);
  }
  const uint8_t * base_ptr = msg.data.data();
  for (size_t i = 0; i < total; ++i) {
    const uint8_t * p = base_ptr + (i / msg.width) * msg.row_step +
      (i % msg.width) * msg.point_step;
    const float x = readPointField<float>(p + off_x, msg.is_bigendian);
    const float y = readPointField<float>(p + off_y, msg.is_bigendian);
    const float z = readPointField<float>(p + off_z, msg.is_bigendian);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    if (read_time) {
      double rel_t = 0.0;
      if (time_dtype == sensor_msgs::msg::PointField::FLOAT32) {
        rel_t = readPointField<float>(p + off_time, msg.is_bigendian);
      } else if (time_dtype == sensor_msgs::msg::PointField::FLOAT64) {
        rel_t = readPointField<double>(p + off_time, msg.is_bigendian);
      } else if (time_dtype == sensor_msgs::msg::PointField::UINT32) {
        rel_t = readPointField<uint32_t>(p + off_time, msg.is_bigendian);
      }
      if (!std::isfinite(rel_t)) {continue;}
      out_rel_times->push_back(rel_t * scale);
    }
    cloud->push_back(pcl::PointXYZ(x, y, z));
  }
  return cloud;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr downsample(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud, double leaf)
{
  auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(cloud);
  voxel.setLeafSize(leaf, leaf, leaf);  // 一个格子只留一个点
  voxel.filter(*filtered);
  return filtered;
}

}  // namespace

// 订阅 /points，可选帧间 / 帧到子地图 GICP；AMCL 独立维护 map -> odom。
class GicpFrontend : public rclcpp::Node
{
public:
  GicpFrontend()
  : Node("gicp_frontend"),
    accumulated_(Eigen::Isometry3d::Identity())
  {
    declare_parameter("points_topic", "/points");
    declare_parameter("ground_truth_topic", "/ground_truth");
    declare_parameter("voxel_leaf", 0.15);
    declare_parameter("max_correspondence_distance", 1.0);
    declare_parameter("num_threads", 4);
    declare_parameter("publish_navigation_odom", true);
    declare_parameter("odom_frame", "odom");
    declare_parameter("base_frame", "base_footprint");
    declare_parameter("self_filter_min", std::vector<double>{-0.30, -0.21, -0.05});// 车体底盘的点云滤除范围，单位 m
    declare_parameter("self_filter_max", std::vector<double>{0.22, 0.21, 0.25});// 车体底盘的点云滤除范围，单位 m
    declare_parameter("min_registration_height", 0.05);
    declare_parameter("alignment_mode", "scan_to_scan");
    declare_parameter("keyframe_translation", 0.4);
    declare_parameter("keyframe_rotation", 0.25);
    declare_parameter("keyframe_max_count", 60);
    declare_parameter("submap_max_keyframes", 10);
    declare_parameter("submap_radius", 8.0);
    declare_parameter("submap_voxel_leaf", 0.2);
    declare_parameter("publish_mapping_keyframes", false);
    declare_parameter("mapping_keyframe_voxel_leaf", 0.1);
    declare_parameter("max_jump_linear_speed", 1.5);
    declare_parameter("max_jump_angular_speed", 2.5);
    declare_parameter("max_jump_linear_margin", 0.10);
    declare_parameter("max_jump_angular_margin", 0.15);
    declare_parameter("max_jump_translation", 0.60);
    declare_parameter("max_jump_rotation", 0.60);
    declare_parameter("max_jump_dt", 0.5);
    declare_parameter("max_jump_z_speed", 0.0);
    declare_parameter("max_jump_z_margin", 0.12);
    declare_parameter("max_jump_z", 0.30);
    declare_parameter("max_iterations", 35);
    declare_parameter("planar_motion_constraint", true);
    declare_parameter("mapping_keyframe_qos_depth", 100);
    declare_parameter("imu_topic", "/imu");
    declare_parameter("imu_bias_samples", 0);
    declare_parameter("deskew_points", false);
    declare_parameter("max_registration_range", 60.0);
    declare_parameter("max_mapping_range", 60.0);

    voxel_leaf_ = get_parameter("voxel_leaf").as_double();
    max_correspondence_distance_ = get_parameter("max_correspondence_distance").as_double();
    num_threads_ = get_parameter("num_threads").as_int();
    publish_navigation_odom_ = get_parameter("publish_navigation_odom").as_bool();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    min_registration_height_ = get_parameter("min_registration_height").as_double();
    const auto self_min = get_parameter("self_filter_min").as_double_array();
    const auto self_max = get_parameter("self_filter_max").as_double_array();
    if (self_min.size() != 3 || self_max.size() != 3) {
      throw std::invalid_argument("Self filter bounds must contain x, y and z");
    }
    for (int axis = 0; axis < 3; ++axis) {
      if (self_min[axis] >= self_max[axis]) {
        throw std::invalid_argument("Self filter minimum must be below maximum");
      }
      self_min_[axis] = self_min[axis];
      self_max_[axis] = self_max[axis];
    }
    if (voxel_leaf_ <= 0.0 || max_correspondence_distance_ <= 0.0 || num_threads_ < 1) {
      throw std::invalid_argument("GICP leaf size, correspondence distance and threads must be positive");
    }
    alignment_mode_ = get_parameter("alignment_mode").as_string();
    mapping_leaf_ = get_parameter("mapping_keyframe_voxel_leaf").as_double();
    max_jump_linear_speed_ = get_parameter("max_jump_linear_speed").as_double();
    max_jump_angular_speed_ = get_parameter("max_jump_angular_speed").as_double();
    max_jump_linear_margin_ = get_parameter("max_jump_linear_margin").as_double();
    max_jump_angular_margin_ = get_parameter("max_jump_angular_margin").as_double();
    max_jump_translation_ = get_parameter("max_jump_translation").as_double();
    max_jump_rotation_ = get_parameter("max_jump_rotation").as_double();
    max_jump_dt_ = get_parameter("max_jump_dt").as_double();
    max_jump_z_speed_ = get_parameter("max_jump_z_speed").as_double();
    max_jump_z_margin_ = get_parameter("max_jump_z_margin").as_double();
    max_jump_z_ = get_parameter("max_jump_z").as_double();
    max_iterations_ = get_parameter("max_iterations").as_int();
    planar_motion_constraint_ = get_parameter("planar_motion_constraint").as_bool();
    imu_bias_target_samples_ = static_cast<size_t>(std::max<int64_t>(
      0, get_parameter("imu_bias_samples").as_int()));
    deskew_points_ = get_parameter("deskew_points").as_bool();
    point_time_unit_ = declare_parameter("point_time_unit", "auto");
    if (point_time_unit_ != "auto" && point_time_unit_ != "s" &&
      point_time_unit_ != "ms" && point_time_unit_ != "ns")
    {
      throw std::invalid_argument("point_time_unit must be auto, s, ms or ns");
    }
    const double imu_time_offset = declare_parameter("imu_time_offset_sec", 0.0);
    if (!std::isfinite(imu_time_offset) || std::abs(imu_time_offset) > 1.0) {
      throw std::invalid_argument("imu_time_offset_sec must be finite and within +/-1 s");
    }
    imu_time_offset_ns_ = std::llround(imu_time_offset * 1e9);
    max_registration_range_ = get_parameter("max_registration_range").as_double();
    max_mapping_range_ = get_parameter("max_mapping_range").as_double();
    const auto mapping_qos_depth = get_parameter("mapping_keyframe_qos_depth").as_int();
    if (!std::isfinite(max_jump_linear_speed_) || max_jump_linear_speed_ <= 0.0 ||
      !std::isfinite(max_jump_angular_speed_) || max_jump_angular_speed_ <= 0.0 ||
      !std::isfinite(max_jump_linear_margin_) || max_jump_linear_margin_ < 0.0 ||
      !std::isfinite(max_jump_angular_margin_) || max_jump_angular_margin_ < 0.0 ||
      !std::isfinite(max_jump_translation_) || max_jump_translation_ <= 0.0 ||
      !std::isfinite(max_jump_rotation_) || max_jump_rotation_ <= 0.0 ||
      !std::isfinite(max_jump_dt_) || max_jump_dt_ <= 0.0 ||
      !std::isfinite(max_jump_z_speed_) || max_jump_z_speed_ < 0.0 ||
      !std::isfinite(max_jump_z_margin_) || max_jump_z_margin_ < 0.0 ||
      !std::isfinite(max_jump_z_) || max_jump_z_ <= 0.0 ||
      max_iterations_ < 5 ||
      mapping_qos_depth < 1)
    {
      throw std::invalid_argument("GICP jump gate parameters and QoS depth must be positive");
    }
    if (get_parameter("publish_mapping_keyframes").as_bool()) {
      if (alignment_mode_ != "scan_to_submap" || !std::isfinite(mapping_leaf_) || mapping_leaf_ <= 0) {
        throw std::invalid_argument("Mapping requires scan_to_submap and a positive mapping leaf size");
      }
      mapping_pub_ = create_publisher<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/mapping_keyframe",
        rclcpp::QoS(static_cast<size_t>(mapping_qos_depth)).transient_local());
      localization_pub_ = create_publisher<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/localization_scan", 1);
    }
    if (alignment_mode_ != "scan_to_scan" && alignment_mode_ != "scan_to_submap") {
      throw std::invalid_argument("alignment_mode must be scan_to_scan or scan_to_submap");
    }
    if (alignment_mode_ == "scan_to_submap") {
      const auto max_count = get_parameter("keyframe_max_count").as_int();
      const auto local_count = get_parameter("submap_max_keyframes").as_int();
      if (max_count < 2 || local_count < 1) {
        throw std::invalid_argument("Keyframe counts must be positive; history must hold at least two");
      }
      my_nav2_frontend::KeyframeSubmap::Config config;
      config.translation = get_parameter("keyframe_translation").as_double();
      config.rotation = get_parameter("keyframe_rotation").as_double();
      config.max_keyframes = static_cast<size_t>(max_count);
      config.max_local_keyframes = static_cast<size_t>(local_count);
      config.radius = get_parameter("submap_radius").as_double();
      config.voxel_leaf = get_parameter("submap_voxel_leaf").as_double();
      submap_ = std::make_unique<my_nav2_frontend::KeyframeSubmap>(config);
      submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/frontend/local_submap", rclcpp::QoS(1).transient_local());
      keyframes_pub_ = create_publisher<nav_msgs::msg::Path>(
        "/frontend/keyframes", rclcpp::QoS(1).transient_local());
    }

    const auto points_topic = get_parameter("points_topic").as_string();
    const auto ground_truth_topic = get_parameter("ground_truth_topic").as_string();

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/lidar_odom", 10);
    if (publish_navigation_odom_) {
      navigation_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    }
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // 离线实测包按时间戳逐帧评估，保留短时积压的扫描。实时传感器沿用低延迟模式。
    const bool reliable_replay = declare_parameter("reliable_replay", false);
    rclcpp::QoS points_qos = rclcpp::SensorDataQoS().keep_last(1);
    rclcpp::QoS imu_qos = rclcpp::SensorDataQoS().keep_last(200);
    if (reliable_replay) {
      points_qos.reliable().keep_last(10);
      imu_qos.reliable();
    }
    const bool use_imu = declare_parameter("use_imu", false);
    frontend_ = declare_parameter("frontend", "gicp");
    if (frontend_ == "ieskf") {
      if (!use_imu || planar_motion_constraint_ || !submap_) {
        throw std::invalid_argument("ieskf requires use_imu=true, planar=false and scan_to_submap");
      }
      my_nav2_frontend::LioConfig c;
      c.init_samples = static_cast<int>(declare_parameter(
        "lio_init_samples", static_cast<int64_t>(imu_bias_target_samples_)));
      const auto initialization = declare_parameter("lio_initialization_mode", "stationary");
      if (initialization != "stationary" && initialization != "moving") {
        throw std::invalid_argument("lio_initialization_mode must be stationary or moving");
      }
      c.moving_initialization = initialization == "moving";
      c.initial_velocity_sigma = declare_parameter(
        "lio_initial_velocity_sigma", c.initial_velocity_sigma);
      lio_init_samples_ = c.init_samples;
      lio_moving_initialization_ = c.moving_initialization;
      c.threads = static_cast<int>(num_threads_);
      c.iterations = declare_parameter("lio_iterations", c.iterations);
      c.min_planes = declare_parameter("lio_min_planes", c.min_planes);
      c.gyro_noise = declare_parameter("lio_gyro_noise", c.gyro_noise);
      c.accel_noise = declare_parameter("lio_accel_noise", c.accel_noise);
      c.gyro_walk = declare_parameter("lio_gyro_walk", c.gyro_walk);
      c.accel_walk = declare_parameter("lio_accel_walk", c.accel_walk);
      c.plane_sigma = declare_parameter("lio_plane_sigma", c.plane_sigma);
      c.neighbor_radius = declare_parameter("lio_neighbor_radius", c.neighbor_radius);
      c.max_residual = declare_parameter("lio_max_residual", c.max_residual);
      c.plane_min_tangent_variance = declare_parameter(
        "lio_plane_min_tangent_variance", c.plane_min_tangent_variance);
      c.plane_max_eigen_ratio = declare_parameter(
        "lio_plane_max_eigen_ratio", c.plane_max_eigen_ratio);
      c.plane_max_normal_variance = declare_parameter(
        "lio_plane_max_normal_variance", c.plane_max_normal_variance);
      c.plane_max_leverage = declare_parameter(
        "lio_plane_max_leverage", c.plane_max_leverage);
      redeskew_keyframes_ = declare_parameter("lio_redeskew_keyframes", false);
      lio_ = std::make_unique<my_nav2_frontend::LioFilter>(c);
      matcher_ = std::make_unique<my_nav2_frontend::PlaneMatcher>(c);
    } else if (frontend_ != "gicp") {
      throw std::invalid_argument("frontend must be gicp or ieskf");
    }
    if (use_imu) {
      const auto imu_topic = get_parameter("imu_topic").as_string();
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, imu_qos,
        std::bind(&GicpFrontend::onImu, this, std::placeholders::_1));
      RCLCPP_INFO(
        get_logger(), "IMU enabled on %s (bias_samples=%zu, deskew=%s)",
        imu_topic.c_str(), imu_bias_target_samples_, deskew_points_ ? "true" : "false");
    }
    points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      points_topic, points_qos,
      std::bind(&GicpFrontend::onCloud, this, std::placeholders::_1));
    ground_truth_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      ground_truth_topic, 10,
      std::bind(&GicpFrontend::onGroundTruth, this, std::placeholders::_1));
    dynamic_clusters_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      declare_parameter("dynamic_clusters_topic", "/dynamic_clusters"), 5,
      std::bind(&GicpFrontend::onDynamicClusters, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "%s mode %s listens to %s; navigation odometry %s. Ground truth is evaluation only.",
      frontend_.c_str(), alignment_mode_.c_str(), points_topic.c_str(),
      publish_navigation_odom_ ? "enabled" : "disabled");
  }

private:
  struct Frame
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    Eigen::Isometry3d ground_truth{Eigen::Isometry3d::Identity()};
    bool have_ground_truth{false};
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  };

  struct PreparedScan
  {
    sensor_msgs::msg::PointCloud2::SharedPtr message;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    std::vector<double> times;
    int64_t begin_ns;
    int64_t end_ns;
  };

  void onGroundTruth(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    tf2::fromMsg(msg->pose.pose, pose);  // 真值位姿，只用来对照
    std::lock_guard<std::mutex> lock(mutex_);
    ground_truth_ = pose;
    ground_truth_stamp_ = rclcpp::Time(msg->header.stamp);
    have_ground_truth_ = true;
  }

  void onDynamicClusters(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    std::vector<Eigen::Vector3d> clusters;
    clusters.reserve(msg->poses.size());
    for (const auto & p : msg->poses) {
      if (std::isfinite(p.position.x) && std::isfinite(p.position.y) &&
        std::isfinite(p.position.z) && p.position.z > 0.0)
      {
        clusters.emplace_back(p.position.x, p.position.y, p.position.z);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_clusters_ = std::move(clusters);
    dynamic_clusters_stamp_ = rclcpp::Time(msg->header.stamp);
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr stripDynamicPoints(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & input,
    const Eigen::Isometry3d & sensor_pose,
    double base_z,
    const rclcpp::Time & stamp)
  {
    if (!input || !publish_navigation_odom_) {
      return input;
    }
    std::vector<Eigen::Vector3d> clusters;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (dynamic_clusters_.empty() ||
        std::abs((stamp - dynamic_clusters_stamp_).seconds()) > 0.6)
      {
        return input;
      }
      clusters = dynamic_clusters_;
    }
    auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    filtered->reserve(input->size());
    const double min_dyn_z = base_z + 0.04;
    for (const auto & pt : *input) {
      const Eigen::Vector3d wp = sensor_pose * Eigen::Vector3d(pt.x, pt.y, pt.z);
      bool is_dyn = false;
      if (wp.z() >= min_dyn_z) {
        for (const auto & c : clusters) {
          const double r = c.z() + 0.16;
          const double dx = wp.x() - c.x();
          const double dy = wp.y() - c.y();
          if (dx * dx + dy * dy <= r * r) {
            is_dyn = true;
            break;
          }
        }
      }
      if (!is_dyn) {
        filtered->push_back(pt);
      }
    }
    return (filtered->size() >= 50) ? filtered : input;
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (msg->header.frame_id.empty() || msg->angular_velocity_covariance[0] < 0.0) {return;}
    if (imu_frame_.empty()) {
      try {
        base_to_imu_ = tf2::transformToEigen(tf_buffer_->lookupTransform(
          base_frame_, msg->header.frame_id, tf2::TimePointZero));
        imu_frame_ = msg->header.frame_id;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Waiting for IMU extrinsic: %s", ex.what());
        return;
      }
    }
    if (msg->header.frame_id != imu_frame_) {return;}
    const auto & w = msg->angular_velocity;
    const int64_t imu_ns = rclcpp::Time(msg->header.stamp).nanoseconds() + imu_time_offset_ns_;
    if (lio_) {
      const auto & a = msg->linear_acceleration;
      if (msg->linear_acceleration_covariance[0] < 0.0 ||
        !lio_->addImu({imu_ns,
          {w.x, w.y, w.z}, {a.x, a.y, a.z}}))
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "IESKF skipped invalid or out-of-order IMU measurement");
        return;
      }
      drainClouds();
      return;
    }
    Eigen::Vector3d rate = base_to_imu_.linear() * Eigen::Vector3d(w.x, w.y, w.z);
    if (!rate.allFinite()) {return;}

    // 启动静止阶段自动估计实车 IMU 3 轴陀螺仪零偏（仅在角速度幅值 < 0.12 rad/s 时累计，防止起步就在转弯污染零偏）
    if (imu_bias_target_samples_ > 0 && !imu_bias_ready_) {
      if (rate.norm() < 0.12) {
        imu_bias_sum_ += rate;
        ++imu_bias_count_;
        if (imu_bias_count_ >= imu_bias_target_samples_) {
          imu_bias_ = imu_bias_sum_ / static_cast<double>(imu_bias_count_);
          imu_bias_ready_ = true;
          RCLCPP_INFO(
            get_logger(), "Calibrated IMU gyro bias (%zu samples): [%.5f, %.5f, %.5f] rad/s",
            imu_bias_count_, imu_bias_.x(), imu_bias_.y(), imu_bias_.z());
        }
      } else if (imu_bias_count_ >= 20) {
        imu_bias_ = imu_bias_sum_ / static_cast<double>(imu_bias_count_);
        imu_bias_ready_ = true;
        RCLCPP_INFO(
          get_logger(), "Early-locked IMU gyro bias (%zu samples): [%.5f, %.5f, %.5f] rad/s",
          imu_bias_count_, imu_bias_.x(), imu_bias_.y(), imu_bias_.z());
      }
    }
    if (imu_bias_ready_) {
      rate -= imu_bias_;
    }
    if (planar_motion_constraint_) {rate.head<2>().setZero();}
    gyro_.add(imu_ns, rate);
  }

  bool deskewCloud(const PreparedScan & scan, pcl::PointCloud<pcl::PointXYZ> & cloud)
  {
    if (!imu_sub_ || scan.times.empty()) {return true;}
    const auto [first, last] = std::minmax_element(scan.times.begin(), scan.times.end());
    const double span = *last - *first;
    constexpr int kBins = 64;
    const int64_t reference_ns = rclcpp::Time(scan.message->header.stamp).nanoseconds();
    const Eigen::Matrix3d r_bl = base_to_lidar_.linear();
    std::array<Eigen::Vector3d, kBins + 1> translations;
    std::array<Eigen::Quaterniond, kBins + 1> rotations;
    if (lio_ && !lio_->prepareDeskew(scan.begin_ns, scan.end_ns)) {return false;}
    for (int b = 0; b <= kBins; ++b) {
      const double t_rel = *first + span * (static_cast<double>(b) / kBins);
      const int64_t point_ns = reference_ns + std::llround(t_rel * 1e9);
      if (lio_) {
        const auto transform = lio_->relativeLidarPose(point_ns);
        if (!transform) {return false;}
        translations[b] = transform->translation();
        rotations[b] = Eigen::Quaterniond(transform->rotation());
      } else {
        const auto rot_base = gyro_.rotation(reference_ns, point_ns);
        if (!rot_base || !rot_base->allFinite()) {return false;}
        translations[b].setZero();
        rotations[b] = Eigen::Quaterniond(r_bl.transpose() * (*rot_base) * r_bl);
      }
    }
    // Interpolate the time lookup table instead of rounding a return to a bin.
    for (size_t i = 0; i < cloud.size(); ++i) {
      const double index = span > 0.0 ?
        std::clamp((scan.times[i] - *first) * kBins / span, 0.0, double(kBins)) : 0.0;
      const int b = std::min(int(index), kBins - 1);
      const double fraction = index - b;
      const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
      const Eigen::Vector3d q = rotations[b].slerp(fraction, rotations[b+1]) * p +
        (1.0 - fraction) * translations[b] + fraction * translations[b+1];
      cloud[i].x = static_cast<float>(q.x());
      cloud[i].y = static_cast<float>(q.y());
      cloud[i].z = static_cast<float>(q.z());
    }
    RCLCPP_INFO_ONCE(get_logger(),
      "IMU deskew with signed point offsets [%.3f, %.3f] ms relative to cloud header",
      *first * 1000.0, *last * 1000.0);
    return true;
  }

  Eigen::Isometry3d predictIncrement(const rclcpp::Time & stamp, double dt)
  {
    Eigen::Isometry3d predicted = Eigen::Isometry3d::Identity();
    // 纯雷达基线：子地图模式用有界恒速预测，帧间模式用单位变换。
    if (submap_ && previous_dt_ > 0.0 && dt <= 2.0 * previous_dt_ && dt <= 0.5) {
      const double ratio = dt / previous_dt_;
      const Eigen::AngleAxisd rotation(last_increment_.rotation());
      predicted.linear() = Eigen::AngleAxisd(
        rotation.angle() * ratio, rotation.axis()).toRotationMatrix();
      predicted.translation() = last_increment_.translation() * ratio;
    }
    if (!imu_sub_ || dt > max_jump_dt_) {return predicted;}

    const auto rotation = gyro_.rotation(previous_.stamp.nanoseconds(), stamp.nanoseconds());
    if (!rotation || !rotation->allFinite() ||
      Eigen::AngleAxisd(*rotation).angle() > std::min(
        max_jump_rotation_, max_jump_angular_speed_ * dt + max_jump_angular_margin_))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "IMU interval missing or implausible; using lidar-only prediction");
      return predicted;
    }
    // 只替换底盘的旋转初值。转回雷达系时补偿前置雷达的杆臂位移。
    Eigen::Isometry3d base = base_to_lidar_ * predicted * base_to_lidar_.inverse();
    base.linear() = *rotation;
    RCLCPP_INFO_ONCE(get_logger(), "Using IMU angular velocity for GICP rotation prediction");
    return base_to_lidar_.inverse() * base * base_to_lidar_;
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const int64_t reference_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    PreparedScan scan{msg, nullptr, {}, reference_ns, reference_ns};
    scan.cloud = finitePoints(*msg, deskew_points_ ? &scan.times : nullptr, point_time_unit_);
    if (scan.cloud->empty()) {return;}
    if (deskew_points_ && !scan.times.empty()) {
      const auto [first, last] = std::minmax_element(scan.times.begin(), scan.times.end());
      if (*first < -0.25 || *last > 0.25 || *last - *first > 0.25) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Point-time offsets outside the supported scan window; check point_time_unit");
        return;
      }
      scan.begin_ns = std::min<int64_t>(reference_ns, reference_ns + std::llround(*first * 1e9));
      scan.end_ns = std::max<int64_t>(reference_ns, reference_ns + std::llround(*last * 1e9));
    } else if (deskew_points_) {
      RCLCPP_WARN_ONCE(get_logger(), "No point-time field; using the cloud header without deskew");
    }
    if (!lio_) {
      processCloud(scan);
      return;
    }
    // Wait for the complete firing interval, including points after the header.
    if (pending_.size() >= 10) {
      pending_.pop_front();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "IESKF waiting for IMU coverage, dropping oldest pending scan");
    }
    pending_.push_back(std::move(scan));
    drainClouds();
  }

  void drainClouds()
  {
    while (!pending_.empty() && lio_->covered(pending_.front().end_ns)) {
      auto scan = std::move(pending_.front());
      pending_.pop_front();
      processCloud(scan);
    }
  }

  void processCloud(PreparedScan & scan)
  {
    const auto & msg = scan.message;
    // 外参从 URDF 的静态 TF 获取，不能直接把雷达位置当成底盘位置。
    if (!have_extrinsic_) {
      try {
        base_to_lidar_ = tf2::transformToEigen(tf_buffer_->lookupTransform(
          base_frame_, msg->header.frame_id, tf2::TimePointZero));
        lidar_frame_ = msg->header.frame_id;
        have_extrinsic_ = true;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Waiting for lidar extrinsic: %s", ex.what());
        return;
      }
    }
    const rclcpp::Time stamp(msg->header.stamp);
    if (msg->header.frame_id != lidar_frame_ ||
      (previous_.cloud && stamp <= previous_.stamp))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Ignoring cloud with a changed frame or non-increasing timestamp");
      return;
    }
    const Eigen::Isometry3d imu_lidar = base_to_imu_.inverse() * base_to_lidar_;
    if (lio_ && !lio_->predict(stamp.nanoseconds(), imu_lidar)) {
      if (lio_->initialized()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "IESKF IMU coverage gap, withholding odometry and map updates");
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "IESKF waiting for %d IMU samples (%s initialization)",
          lio_init_samples_, lio_moving_initialization_ ? "moving" : "stationary");
      }
      return;
    }
    // Self-returns are fixed on the robot, so remove them in the raw lidar
    // frame before applying the static-world motion compensation.
    auto cloud = scan.cloud;
    size_t kept = 0;
    for (size_t i = 0; i < cloud->size(); ++i) {
      const auto & point = (*cloud)[i];
      const Eigen::Vector3d base = base_to_lidar_ * Eigen::Vector3d(point.x, point.y, point.z);
      if ((base.array() >= self_min_.array()).all() &&
        (base.array() <= self_max_.array()).all()) {continue;}
      (*cloud)[kept] = point;
      if (!scan.times.empty()) {scan.times[kept] = scan.times[i];}
      ++kept;
    }
    cloud->resize(kept);
    if (!scan.times.empty()) {scan.times.resize(kept);}
    if (cloud->size() < 50) {return;}
    if (deskew_points_ && !scan.times.empty()) {
      // Preserve raw coordinates only when the posterior refresh might use them.
      if (lio_ && redeskew_keyframes_) {
        cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(*cloud);
      }
      if (!deskewCloud(scan, *cloud)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Incomplete IMU coverage for scan deskew");
        if (lio_) {return;}
        // Legacy rotation-only GICP can use a complete raw scan.
      }
    }

    using Cloud = pcl::PointCloud<pcl::PointXYZ>;
    const auto extractClouds = [&](const Cloud::Ptr & input) {
        auto registration = std::make_shared<Cloud>();
        auto mapping = mapping_pub_ ? std::make_shared<Cloud>() : nullptr;
        registration->reserve(input->size());
        const double max_reg_r2 = max_registration_range_ * max_registration_range_;
        const double max_map_r2 = max_mapping_range_ * max_mapping_range_;
        for (const auto & point : *input) {
          const double r2 = static_cast<double>(point.x) * point.x +
            static_cast<double>(point.y) * point.y + static_cast<double>(point.z) * point.z;
          const Eigen::Vector3d base = base_to_lidar_ *
            Eigen::Vector3d(point.x, point.y, point.z);
          if (mapping && r2 <= max_map_r2) {mapping->push_back(point);}
          if (r2 > max_reg_r2 || base.z() < min_registration_height_) {continue;}
          registration->push_back(point);
        }
        if (registration->size() >= 50) {
          registration = downsample(registration, voxel_leaf_);
        }
        return std::make_pair(registration, mapping);
      };
    auto [registration_cloud, mapping_cloud] = extractClouds(cloud);
    cloud = registration_cloud;
    if (cloud->size() < 50) {return;}

    Frame current;
    current.cloud = cloud;
    current.stamp = stamp;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      current.ground_truth = ground_truth_;
      current.have_ground_truth = have_ground_truth_ &&
        std::abs((stamp - ground_truth_stamp_).seconds()) < 0.05;
    }

    if (!previous_.cloud) {
      if (lio_) {
        lio_->commit();
        RCLCPP_INFO(get_logger(), "IESKF initialized at %.6f (%s), gyro bias norm %.6f rad/s",
          stamp.seconds(), lio_moving_initialization_ ? "moving" : "stationary",
          lio_->state().bg.norm());
      }
      previous_ = current;  // 第一帧只当目标，没有相对运动
      if (submap_) {
        if (submap_->addIfNeeded(cloud, accumulated_, stamp.nanoseconds())) {
          publishMappingKeyframe(mapping_cloud, msg->header.stamp);
        }
        submap_->target(accumulated_.translation());
        publishSubmap(msg->header.stamp);
      }
      publish(msg->header.stamp, accumulated_, 0.0);
      return;
    }

    const double dt = (current.stamp - previous_.stamp).seconds();
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d candidate = Eigen::Isometry3d::Identity();
    bool aligned = false;
    if (lio_) {
      const auto guess = lio_->lidarPose();
      const auto target = submap_->target(guess.translation());
      const Eigen::Isometry3d sensor_pose = base_to_lidar_ * guess;
      const auto source = stripDynamicPoints(current.cloud, sensor_pose,
        (sensor_pose * base_to_lidar_.inverse()).translation().z(), stamp);
      aligned = matcher_->correct(*lio_, *source, target, imu_lidar);
      if (!aligned) {
        RCLCPP_WARN(get_logger(), "IESKF rejected plane update (%d constraints)",
          lio_->lastPlanes().count);
        return;
      }
      candidate = lio_->lidarPose();
      delta = accumulated_.inverse() * candidate;
    } else if (submap_) {
      const Eigen::Isometry3d guess = accumulated_ * predictIncrement(stamp, dt);
      const auto target = submap_->target(guess.translation());
      if (target->size() >= 50) {
        aligned = align(target, current.cloud, candidate, guess);
        delta = accumulated_.inverse() * candidate;
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Local submap has fewer than 50 points; reduce submap_voxel_leaf");
      }
    } else {
      aligned = align(previous_.cloud, current.cloud, delta, predictIncrement(stamp, dt));
      candidate = accumulated_ * delta;
    }
    if (!aligned) {
      // 保留最后成功帧，恢复时仍能补回中间的运动；不伪造新的 odom / TF。
      return;
    }

    if (!candidate.matrix().allFinite() || !delta.matrix().allFinite()) {
      RCLCPP_WARN(get_logger(), "Reject non-finite frontend transform");
      return;
    }

    if (planar_motion_constraint_) {
      // 平地仿真场景中，竖墙为主的走廊对 z / roll / pitch 约束偏弱。
      // 先拦截极端 3D 发散，再在底盘系投影到 SE(2) 后做时间步长跳变门控，
      // 避免竖墙无约束的 Z 方向微小滑动误拒正常 XY 帧，同时消除高度与倾角漂移。
      const double raw_step = delta.translation().norm();
      const double raw_turn = Eigen::AngleAxisd(delta.rotation()).angle();
      if (raw_step > 1.0 || std::abs(raw_turn) > 1.0) {
        RCLCPP_WARN(
          get_logger(), "Reject raw 3D GICP divergence %.3f m, %.3f rad over dt=%.3f s",
          raw_step, raw_turn, dt);
        return;
      }
      Eigen::Isometry3d base_pose = base_to_lidar_ * candidate * base_to_lidar_.inverse();
      const double yaw = std::atan2(base_pose.linear()(1, 0), base_pose.linear()(0, 0));
      base_pose.translation().z() = 0.0;
      base_pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      candidate = base_to_lidar_.inverse() * base_pose * base_to_lidar_;
      delta = accumulated_.inverse() * candidate;
    }

    const double effective_dt = std::min(std::max(dt, 0.0), max_jump_dt_);
    const double max_step = std::min(
      max_jump_translation_, max_jump_linear_speed_ * effective_dt + max_jump_linear_margin_);
    const double max_turn = std::min(
      max_jump_rotation_, max_jump_angular_speed_ * effective_dt + max_jump_angular_margin_);
    const double step = delta.translation().norm();
    const double turn = Eigen::AngleAxisd(delta.rotation()).angle();
    if (!candidate.matrix().allFinite() || !delta.matrix().allFinite() ||
      step > max_step || std::abs(turn) > max_turn)
    {
      RCLCPP_WARN(
        get_logger(),
        "Reject %s step %.3f m (limit %.3f m), %.3f rad (limit %.3f rad) over dt=%.3f s",
        frontend_.c_str(), step, max_step, turn, max_turn, dt);
      return;
    }
    if (!planar_motion_constraint_ && max_jump_z_speed_ > 0.0) {
      const Eigen::Isometry3d prev_base = base_to_lidar_ * accumulated_ * base_to_lidar_.inverse();
      const Eigen::Isometry3d cand_base = base_to_lidar_ * candidate * base_to_lidar_.inverse();
      const double dz = std::abs(cand_base.translation().z() - prev_base.translation().z());
      const double max_step_z = std::min(
        max_jump_z_, max_jump_z_speed_ * effective_dt + max_jump_z_margin_);
      if (dz > max_step_z) {
        RCLCPP_WARN(
          get_logger(),
          "Reject %s vertical Z jump %.3f m (limit %.3f m) over dt=%.3f s",
          frontend_.c_str(), dz, max_step_z, dt);
        return;
      }
    }

    if (lio_) {
      // The lidar correction can change velocity and IMU biases. Reconstruct
      // a keyframe from those posterior values before fusing it into the map.
      // The already-consumed plane residuals are not applied a second time.
      if (redeskew_keyframes_ && deskew_points_ && !scan.times.empty() &&
        submap_->needsKeyframe(candidate, stamp.nanoseconds()))
      {
        auto refined = std::make_shared<Cloud>(*scan.cloud);
        if (deskewCloud(scan, *refined)) {
          auto [refined_reg, refined_map] = extractClouds(refined);
          if (refined_reg->size() >= 50) {
            cloud = refined_reg;
            mapping_cloud = refined_map;
            RCLCPP_INFO_ONCE(get_logger(), "IESKF keyframes refreshed using posterior IMU state");
          }
        }
      }
      lio_->commit();
      if (lio_->recovering()) {
        RCLCPP_INFO(get_logger(), "IESKF recovered after IMU gap at %.6f using local map, dt=%.3fs",
          stamp.seconds(), dt);
      }
      const auto & planes = lio_->lastPlanes();
      const auto & state = lio_->state();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "IESKF planes=%d rms=%.4f m speed=%.3f m/s |bg|=%.5f rad/s |ba|=%.4f m/s^2",
        planes.count, std::sqrt(planes.squared_error / planes.count), state.velocity.norm(),
        state.bg.norm(), state.ba.norm());
    }
    accumulated_ = candidate;
    last_increment_ = delta;
    previous_dt_ = dt;
    if (submap_) {
      const Eigen::Isometry3d sensor_pose = publish_navigation_odom_ ?
        base_to_lidar_ * accumulated_ : accumulated_;
      const double base_z = publish_navigation_odom_ ?
        (base_to_lidar_ * accumulated_ * base_to_lidar_.inverse()).translation().z() : 0.0;
      auto static_cloud = stripDynamicPoints(cloud, sensor_pose, base_z, stamp);
      const bool is_keyframe = submap_->addIfNeeded(static_cloud, accumulated_, stamp.nanoseconds());
      // Allow a stationary robot to verify a fix or accept a new initial pose.
      // Supplemental observations never enter the local map or the mapping archive.
      if (is_keyframe || (localization_pub_ && localization_pub_->get_subscription_count() &&
        stamp.nanoseconds() - last_mapping_stamp_ >= 500000000LL))
      {
        auto static_mapping = stripDynamicPoints(mapping_cloud, sensor_pose, base_z, stamp);
        publishMappingKeyframe(static_mapping, msg->header.stamp, is_keyframe);
      }
      submap_->target(accumulated_.translation());
      publishSubmap(msg->header.stamp);
    }
    publish(msg->header.stamp, accumulated_, dt);
    if (!lio_) {logComparison(previous_, current, delta);}
    previous_ = current;
  }

  void publishMappingKeyframe(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud,
    const builtin_interfaces::msg::Time & stamp, bool is_keyframe = true)
  {
    if (!mapping_pub_) {return;}
    my_nav2_interfaces::msg::MappingKeyframe keyframe;
    keyframe.header.stamp = stamp;
    keyframe.header.frame_id = publish_navigation_odom_ ? odom_frame_ : "lidar_odom";
    keyframe.id = submap_->keyframes().back().id;
    // cloud 是雷达点，所以只左乘 E；不能使用底盘位姿的 E*T*E^-1。
    const Eigen::Isometry3d sensor_pose = publish_navigation_odom_ ?
      base_to_lidar_ * accumulated_ : accumulated_;
    keyframe.pose = tf2::toMsg(sensor_pose);
    pcl::toROSMsg(*downsample(cloud, mapping_leaf_), keyframe.cloud);
    keyframe.cloud.header.stamp = stamp;
    keyframe.cloud.header.frame_id = lidar_frame_;
    last_mapping_stamp_ = rclcpp::Time(stamp).nanoseconds();
    (is_keyframe ? mapping_pub_ : localization_pub_)->publish(keyframe);
  }

  bool align(
    const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & target,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & source,
    Eigen::Isometry3d & estimate, const Eigen::Isometry3d & guess)
  {
    small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> scan_registration;
    // 子地图不变时复用 KD 树和协方差；旧模式仍保持独立帧间配准。
    auto & registration = submap_ ? submap_registration_ : scan_registration;
    registration.setRegistrationType("GICP");  // 用局部协方差，不是点到点 ICP
    registration.setNumThreads(static_cast<int>(num_threads_));
    registration.setNumNeighborsForCovariance(20);
    registration.setMaxCorrespondenceDistance(max_correspondence_distance_);
    registration.setMaximumIterations(static_cast<int>(max_iterations_));
    registration.setInputTarget(target);
    registration.setInputSource(source);  // 当前帧被对齐过去

    pcl::PointCloud<pcl::PointXYZ> aligned;
    registration.align(aligned, guess.matrix().cast<float>());
    if (!registration.hasConverged() || registration.getRegistrationResult().num_inliers < 50) {
      RCLCPP_WARN(get_logger(), "GICP did not converge");
      return false;
    }
    const Eigen::Matrix4d matrix = registration.getFinalTransformation().cast<double>();
    if (!matrix.allFinite()) {
      return false;
    }
    const Eigen::Quaterniond rotation(matrix.block<3, 3>(0, 0));
    if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-6) {
      return false;
    }
    estimate = Eigen::Isometry3d::Identity();
    estimate.linear() = rotation.normalized().toRotationMatrix();
    estimate.translation() = matrix.block<3, 1>(0, 3);
    return true;
  }

  void publishSubmap(const builtin_interfaces::msg::Time & stamp)
  {
    const bool changed = published_revision_ != submap_->revision();
    if (!changed && (rclcpp::Time(stamp) - rclcpp::Time(submap_message_.header.stamp)).seconds() < 1.0) {
      return;
    }
    if (changed) {
      const auto target = submap_->target(accumulated_.translation());
      pcl::PointCloud<pcl::PointXYZ> visible;
      if (publish_navigation_odom_) {
        // 初始雷达系 -> 初始底盘系；与现有导航 odom 原点一致，不额外发布 TF。
        pcl::transformPointCloud(*target, visible, base_to_lidar_.matrix().cast<float>());
      } else {
        visible = *target;
      }
      pcl::toROSMsg(visible, submap_message_);
      submap_message_.header.frame_id = publish_navigation_odom_ ? odom_frame_ : "lidar_odom";
      keyframes_message_.poses.clear();
      for (const auto & frame : submap_->keyframes()) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = submap_message_.header.frame_id;
        pose.header.stamp = rclcpp::Time(frame.stamp_ns, RCL_ROS_TIME);
        const Eigen::Isometry3d visible_pose = publish_navigation_odom_ ?
          base_to_lidar_ * frame.pose * base_to_lidar_.inverse() : frame.pose;
        pose.pose = tf2::toMsg(visible_pose);
        keyframes_message_.poses.push_back(pose);
      }
      published_revision_ = submap_->revision();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "Submap: %zu stored keyframes, %zu local keyframes, %zu points",
        submap_->keyframes().size(), submap_->selectedIds().size(), target->size());
    }
    // 静止时也以 1 Hz 刷新消息时间，RViz 后加入订阅时仍可使用当前 map -> odom。
    submap_message_.header.stamp = stamp;
    keyframes_message_.header = submap_message_.header;
    submap_pub_->publish(submap_message_);
    keyframes_pub_->publish(keyframes_message_);
  }

  void logComparison(
    const Frame & previous, const Frame & current, const Eigen::Isometry3d & delta)
  {
    if (!previous.have_ground_truth || !current.have_ground_truth) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "GICP moved %.3f m", delta.translation().norm());
      return;
    }
    const Eigen::Isometry3d truth = base_to_lidar_.inverse() *
      previous.ground_truth.inverse() * current.ground_truth * base_to_lidar_;
    const Eigen::Isometry3d error = truth.inverse() * delta;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "GICP %.3f m, ground truth %.3f m, error %.3f m",
      delta.translation().norm(), truth.translation().norm(), error.translation().norm());
  }

  void publish(
    const builtin_interfaces::msg::Time & stamp, const Eigen::Isometry3d & pose, double dt)
  {
    const geometry_msgs::msg::Pose pose_msg = tf2::toMsg(pose);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "lidar_odom";  // 单独的坐标系，不接到 map
    odom.child_frame_id = "lidar_base";
    odom.pose.pose = pose_msg;
    odom_pub_->publish(odom);

    // odom 原点是第一帧的底盘位姿。E * T_L0_Lt * E^-1 同时补偿雷达杆臂。
    // 仅在启用平面运动约束时压平 z/roll/pitch；室外 6-DoF 实车模式保留完整三维位姿。
    Eigen::Isometry3d base_pose = base_to_lidar_ * pose * base_to_lidar_.inverse();
    if (planar_motion_constraint_) {
      const double yaw = std::atan2(base_pose.linear()(1, 0), base_pose.linear()(0, 0));
      base_pose.translation().z() = 0.0;
      base_pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    if (publish_navigation_odom_) {
      odom.header.frame_id = odom_frame_;
      odom.child_frame_id = base_frame_;
      odom.pose.pose = tf2::toMsg(base_pose);
      if (lio_) {
        const auto body = lio_->bodyEstimate(base_to_lidar_, base_to_imu_.inverse());
        odom.twist.twist.linear.x = body.twist[0];
        odom.twist.twist.linear.y = body.twist[1];
        odom.twist.twist.linear.z = body.twist[2];
        odom.twist.twist.angular.x = body.twist[3];
        odom.twist.twist.angular.y = body.twist[4];
        odom.twist.twist.angular.z = body.twist[5];
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 6; ++c) {
            odom.pose.covariance[6*r+c] = body.pose_cov(r,c);
            odom.twist.covariance[6*r+c] = body.twist_cov(r,c);
          }
        }
      } else {
        if (dt > 0.0) {
          const Eigen::Vector3d velocity = base_pose.linear().transpose() *
            (base_pose.translation() - previous_base_pose_.translation()) / dt;
          odom.twist.twist.linear.x = velocity.x();
          odom.twist.twist.linear.y = velocity.y();
          const Eigen::Matrix3d rotation = previous_base_pose_.linear().transpose() * base_pose.linear();
          odom.twist.twist.angular.z = std::atan2(rotation(1, 0), rotation(0, 0)) / dt;
        }
        // 固定协方差是仿真初始值，还不是由配准 Hessian 估计的置信度。
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.02;
        odom.pose.covariance[35] = 0.03;
        odom.twist.covariance[0] = odom.twist.covariance[7] = 0.04;
        odom.twist.covariance[35] = 0.06;
        for (const auto index : {14, 21, 28}) {
          odom.pose.covariance[index] = odom.twist.covariance[index] = 1e6;
        }
      }
      navigation_odom_pub_->publish(odom);
    }
    previous_base_pose_ = base_pose;

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = odom.child_frame_id;
    transform.transform.translation.x = odom.pose.pose.position.x;
    transform.transform.translation.y = odom.pose.pose.position.y;
    transform.transform.translation.z = odom.pose.pose.position.z;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  double voxel_leaf_{0.15};
  double max_correspondence_distance_{1.0};
  int64_t num_threads_{4};
  bool publish_navigation_odom_{true};
  bool have_extrinsic_{false};
  std::string odom_frame_;
  std::string base_frame_;
  std::string lidar_frame_;
  std::string imu_frame_;
  Eigen::Isometry3d base_to_imu_{Eigen::Isometry3d::Identity()};
  std::string frontend_;
  std::unique_ptr<my_nav2_frontend::LioFilter> lio_;
  std::unique_ptr<my_nav2_frontend::PlaneMatcher> matcher_;
  std::deque<PreparedScan> pending_;
  std::string point_time_unit_;
  int64_t imu_time_offset_ns_{0};
  my_nav2_frontend::GyroBuffer gyro_;
  size_t imu_bias_target_samples_{0};
  int lio_init_samples_{0};
  bool lio_moving_initialization_{false};
  size_t imu_bias_count_{0};
  Eigen::Vector3d imu_bias_sum_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d imu_bias_{Eigen::Vector3d::Zero()};
  bool imu_bias_ready_{false};
  bool deskew_points_{false};
  bool redeskew_keyframes_{false};
  double max_registration_range_{60.0};
  double max_mapping_range_{60.0};
  Eigen::Vector3d self_min_;
  Eigen::Vector3d self_max_;
  double min_registration_height_{0.05};
  double mapping_leaf_{0.1};
  double max_jump_linear_speed_{1.5};
  double max_jump_angular_speed_{2.5};
  double max_jump_linear_margin_{0.10};
  double max_jump_angular_margin_{0.15};
  double max_jump_translation_{0.60};
  double max_jump_rotation_{0.60};
  double max_jump_dt_{0.5};
  double max_jump_z_speed_{0.0};
  double max_jump_z_margin_{0.12};
  double max_jump_z_{0.30};
  int64_t max_iterations_{35};
  bool planar_motion_constraint_{true};
  std::string alignment_mode_;
  std::unique_ptr<my_nav2_frontend::KeyframeSubmap> submap_;
  small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> submap_registration_;
  uint64_t published_revision_{0};
  sensor_msgs::msg::PointCloud2 submap_message_;
  nav_msgs::msg::Path keyframes_message_;
  Eigen::Isometry3d last_increment_{Eigen::Isometry3d::Identity()};
  double previous_dt_{0.0};

  Eigen::Isometry3d accumulated_;
  Eigen::Isometry3d base_to_lidar_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d previous_base_pose_{Eigen::Isometry3d::Identity()};
  Frame previous_;
  Eigen::Isometry3d ground_truth_{Eigen::Isometry3d::Identity()};
  bool have_ground_truth_{false};
  rclcpp::Time ground_truth_stamp_{0, 0, RCL_ROS_TIME};
  std::vector<Eigen::Vector3d> dynamic_clusters_;
  rclcpp::Time dynamic_clusters_stamp_{0, 0, RCL_ROS_TIME};
  std::mutex mutex_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr navigation_odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr submap_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr keyframes_pub_;
  rclcpp::Publisher<my_nav2_interfaces::msg::MappingKeyframe>::SharedPtr mapping_pub_;
  rclcpp::Publisher<my_nav2_interfaces::msg::MappingKeyframe>::SharedPtr localization_pub_;
  int64_t last_mapping_stamp_{0};
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ground_truth_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr dynamic_clusters_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GicpFrontend>());
  rclcpp::shutdown();
  return 0;
}
