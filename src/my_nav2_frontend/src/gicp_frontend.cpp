// 雷达前端：保留帧间 GICP，可选关键帧局部子地图配准。
// 订阅 /points（16 线雷达，PointCloud2），发布 /lidar_odom（nav_msgs::Odometry）
// /lidar_odom 保留雷达原始结果；/odom 和 odom -> base_footprint 供 Nav2 使用。
// /ground_truth 只用来在终端里对照误差，不参与计算。
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <stdexcept>
#include <vector>

#include "my_nav2_frontend/gyro_buffer.hpp"
#include "my_nav2_frontend/keyframe_submap.hpp"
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

pcl::PointCloud<pcl::PointXYZ>::Ptr finitePoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  std::vector<double> * out_rel_times = nullptr)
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
  if (off_x < 0 || off_y < 0 || off_z < 0 || msg.point_step == 0 ||
    msg.data.size() < total * msg.point_step)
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

  const bool read_time = (out_rel_times != nullptr && off_time >= 0);
  if (read_time) {
    out_rel_times->reserve(total);
  }
  const uint8_t * base_ptr = msg.data.data();
  for (size_t i = 0; i < total; ++i) {
    const uint8_t * p = base_ptr + i * msg.point_step;
    float x = 0.0f, y = 0.0f, z = 0.0f;
    std::memcpy(&x, p + off_x, sizeof(float));
    std::memcpy(&y, p + off_y, sizeof(float));
    std::memcpy(&z, p + off_z, sizeof(float));
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    cloud->push_back(pcl::PointXYZ(x, y, z));
    if (read_time) {
      double rel_t = 0.0;
      if (time_dtype == sensor_msgs::msg::PointField::FLOAT32) {
        float t32 = 0.0f;
        std::memcpy(&t32, p + off_time, sizeof(float));
        rel_t = static_cast<double>(t32);
      } else if (time_dtype == sensor_msgs::msg::PointField::FLOAT64) {
        std::memcpy(&rel_t, p + off_time, sizeof(double));
      } else if (time_dtype == sensor_msgs::msg::PointField::UINT32) {
        uint32_t tns = 0;
        std::memcpy(&tns, p + off_time, sizeof(uint32_t));
        rel_t = static_cast<double>(tns) * 1e-9;
      }
      // 兼容毫秒或秒单位：若偏置绝对值在 (0.5, 200.0) 区间视为毫秒（部分驱动按 ms 写入）
      if (std::isfinite(rel_t) && std::abs(rel_t) > 0.5 && std::abs(rel_t) <= 200.0) {
        rel_t *= 1e-3;
      }
      out_rel_times->push_back(std::isfinite(rel_t) ? rel_t : 0.0);
    }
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
    declare_parameter("self_filter_min", std::vector<double>{-0.30, -0.21, -0.05});
    declare_parameter("self_filter_max", std::vector<double>{0.22, 0.21, 0.25});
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
    if (declare_parameter("use_imu", false)) {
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
      "GICP mode %s listens to %s; navigation odometry %s. Ground truth is evaluation only.",
      alignment_mode_.c_str(), points_topic.c_str(),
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
        imu_to_base_rotation_ = tf2::transformToEigen(tf_buffer_->lookupTransform(
          base_frame_, msg->header.frame_id, tf2::TimePointZero)).rotation();
        imu_frame_ = msg->header.frame_id;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Waiting for IMU extrinsic: %s", ex.what());
        return;
      }
    }
    if (msg->header.frame_id != imu_frame_) {return;}
    const auto & w = msg->angular_velocity;
    Eigen::Vector3d rate = imu_to_base_rotation_ * Eigen::Vector3d(w.x, w.y, w.z);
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
    gyro_.add(rclcpp::Time(msg->header.stamp).nanoseconds(), rate);
  }

  void deskewCloud(
    const rclcpp::Time & stamp,
    const std::vector<double> & rel_times,
    pcl::PointCloud<pcl::PointXYZ> & cloud) const
  {
    if (!imu_sub_ || !deskew_points_ || rel_times.size() != cloud.size() || cloud.empty()) {
      return;
    }
    double t_min = rel_times.front();
    double t_max = rel_times.front();
    for (double t : rel_times) {
      t_min = std::min(t_min, t);
      t_max = std::max(t_max, t);
    }
    const double span = t_max - t_min;
    if (!std::isfinite(span) || span < 0.005 || span > 0.25) {
      return;
    }

    // 预计算 64 档相对旋转查表，将整圈 Velodyne 扫描（~100 ms）内每个点反旋对齐到帧基准时刻
    constexpr int kBins = 64;
    const int64_t ref_ns = stamp.nanoseconds();
    const Eigen::Matrix3d r_bl = base_to_lidar_.linear();
    const Eigen::Matrix3d r_lb = r_bl.transpose();
    std::array<Eigen::Matrix3d, kBins + 1> lut;
    bool any_valid = false;
    for (int b = 0; b <= kBins; ++b) {
      const double t_rel = t_min + span * (static_cast<double>(b) / static_cast<double>(kBins));
      const int64_t pt_ns = ref_ns + static_cast<int64_t>(std::llround(t_rel * 1e9));
      const auto rot_base = gyro_.rotation(ref_ns, pt_ns);
      if (rot_base && rot_base->allFinite()) {
        lut[static_cast<size_t>(b)] = r_lb * (*rot_base) * r_bl;
        any_valid = true;
      } else {
        lut[static_cast<size_t>(b)] = Eigen::Matrix3d::Identity();
      }
    }
    if (!any_valid) {
      return;
    }
    const double inv_span = static_cast<double>(kBins) / span;
    for (size_t i = 0; i < cloud.size(); ++i) {
      const int idx = std::clamp(
        static_cast<int>(std::llround((rel_times[i] - t_min) * inv_span)), 0, kBins);
      const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
      const Eigen::Vector3d q = lut[static_cast<size_t>(idx)] * p;
      cloud[i].x = static_cast<float>(q.x());
      cloud[i].y = static_cast<float>(q.y());
      cloud[i].z = static_cast<float>(q.z());
    }
    RCLCPP_INFO_ONCE(
      get_logger(), "IMU per-point motion deskewing active (scan span=%.3f s)", span);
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
    std::vector<double> rel_times;
    auto cloud = finitePoints(*msg, deskew_points_ ? &rel_times : nullptr);
    if (deskew_points_ && !rel_times.empty()) {
      deskewCloud(stamp, rel_times, *cloud);
    }
    // 车尾会被雷达扫到。这些点固定在车上，不能作为环境约束参与里程计配准。
    auto environment = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    auto mapping_cloud = mapping_pub_ ? std::make_shared<pcl::PointCloud<pcl::PointXYZ>>() : nullptr;
    environment->reserve(cloud->size());
    const double max_reg_r2 = max_registration_range_ * max_registration_range_;
    const double max_map_r2 = max_mapping_range_ * max_mapping_range_;
    for (const auto & point : *cloud) {
      const double r2 =
        static_cast<double>(point.x) * point.x +
        static_cast<double>(point.y) * point.y +
        static_cast<double>(point.z) * point.z;
      const Eigen::Vector3d base = base_to_lidar_ *
        Eigen::Vector3d(point.x, point.y, point.z);
      if ((base.array() >= self_min_.array()).all() &&
        (base.array() <= self_max_.array()).all())
      {
        continue;
      }
      if (mapping_cloud && r2 <= max_map_r2) {mapping_cloud->push_back(point);}
      // 建图保留地面；配准仍使用原来的离地结构，导航基线不变。
      if (r2 > max_reg_r2 || base.z() < min_registration_height_) {continue;}
      environment->push_back(point);
    }
    cloud = environment;
    if (cloud->size() < 50) {
      return;  // 点太少，协方差估不出来
    }
    cloud = downsample(cloud, voxel_leaf_);
    if (cloud->size() < 50) {
      return;
    }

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
    const auto prediction = predictIncrement(stamp, dt);
    Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d candidate = Eigen::Isometry3d::Identity();
    bool aligned = false;
    if (submap_) {
      const Eigen::Isometry3d guess = accumulated_ * prediction;
      const auto target = submap_->target(guess.translation());
      if (target->size() >= 50) {
        aligned = align(target, current.cloud, candidate, guess);
        delta = accumulated_.inverse() * candidate;
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Local submap has fewer than 50 points; reduce submap_voxel_leaf");
      }
    } else {
      aligned = align(previous_.cloud, current.cloud, delta, prediction);
      candidate = accumulated_ * delta;
    }
    if (!aligned) {
      // 保留最后成功帧，恢复时仍能补回中间的运动；不伪造新的 odom / TF。
      return;
    }

    if (!candidate.matrix().allFinite() || !delta.matrix().allFinite()) {
      RCLCPP_WARN(get_logger(), "Reject non-finite GICP transform");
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
        "Reject GICP step %.3f m (limit %.3f m), %.3f rad (limit %.3f rad) over dt=%.3f s",
        step, max_step, turn, max_turn, dt);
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
          "Reject GICP vertical Z jump %.3f m (limit %.3f m) over dt=%.3f s",
          dz, max_step_z, dt);
        return;
      }
    }

    // 子地图配准直接给出绝对位姿，不能再乘一次 accumulated_。
    accumulated_ = candidate;
    last_increment_ = delta;
    previous_dt_ = dt;
    if (submap_) {
      const Eigen::Isometry3d sensor_pose = publish_navigation_odom_ ?
        base_to_lidar_ * accumulated_ : accumulated_;
      const double base_z = publish_navigation_odom_ ?
        (base_to_lidar_ * accumulated_ * base_to_lidar_.inverse()).translation().z() : 0.0;
      auto static_cloud = stripDynamicPoints(cloud, sensor_pose, base_z, stamp);
      if (submap_->addIfNeeded(static_cloud, accumulated_, stamp.nanoseconds())) {
        auto static_mapping = stripDynamicPoints(mapping_cloud, sensor_pose, base_z, stamp);
        publishMappingKeyframe(static_mapping, msg->header.stamp);
      }
      submap_->target(accumulated_.translation());
      publishSubmap(msg->header.stamp);
    }
    publish(msg->header.stamp, accumulated_, dt);
    logComparison(previous_, current, delta);
    previous_ = current;
  }

  void publishMappingKeyframe(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr & cloud,
    const builtin_interfaces::msg::Time & stamp)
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
    mapping_pub_->publish(keyframe);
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
  Eigen::Matrix3d imu_to_base_rotation_{Eigen::Matrix3d::Identity()};
  my_nav2_frontend::GyroBuffer gyro_;
  size_t imu_bias_target_samples_{0};
  size_t imu_bias_count_{0};
  Eigen::Vector3d imu_bias_sum_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d imu_bias_{Eigen::Vector3d::Zero()};
  bool imu_bias_ready_{false};
  bool deskew_points_{false};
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
