// 15 维紧耦合点面 IESKF 激光-惯性前端节点。
// 统一完成点云预处理、帧内 IMU 去畸变、有界局部关键帧子图维护、动静点剥离与 6-DoF 位姿发布。
// /lidar_odom 在首帧雷达坐标系中，/odom 在按初始重力水平调平的底盘原点坐标系中。
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "dynamic_voxel_mapping/measured_points.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "my_nav2_frontend/keyframe_submap.hpp"
#include "my_nav2_frontend/plane_matcher.hpp"
#include "my_nav2_interfaces/msg/mapping_keyframe.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pcl/common/transforms.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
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

using CloudI = my_nav2_frontend::KeyframeSubmap::Cloud;

CloudI::Ptr finitePoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  std::vector<double> * out_rel_times = nullptr, const std::string & time_unit = "auto")
{
  const size_t total = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  auto cloud = std::make_shared<CloudI>();
  cloud->reserve(total);
  if (out_rel_times) {
    out_rel_times->clear();
  }

  int off_x = -1, off_y = -1, off_z = -1, off_intensity = -1, off_time = -1;
  uint8_t intensity_dtype = 0;
  uint8_t time_dtype = 0;
  for (const auto & f : msg.fields) {
    if (f.name == "x" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      off_x = static_cast<int>(f.offset);
    } else if (f.name == "y" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      off_y = static_cast<int>(f.offset);
    } else if (f.name == "z" && f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      off_z = static_cast<int>(f.offset);
    } else if ((f.name == "intensity" || f.name == "reflectivity") &&
      (f.datatype == sensor_msgs::msg::PointField::FLOAT32 ||
      f.datatype == sensor_msgs::msg::PointField::FLOAT64 ||
      f.datatype == sensor_msgs::msg::PointField::UINT8 ||
      f.datatype == sensor_msgs::msg::PointField::UINT16 ||
      f.datatype == sensor_msgs::msg::PointField::UINT32 ||
      f.datatype == sensor_msgs::msg::PointField::INT32))
    {
      off_intensity = static_cast<int>(f.offset);
      intensity_dtype = f.datatype;
    } else if ((f.name == "time" || f.name == "t" || f.name == "timestamp") &&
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
  if (!fits(off_x, 4) || !fits(off_y, 4) || !fits(off_z, 4) || msg.point_step == 0) {
    pcl::PointCloud<pcl::PointXYZ> raw;
    pcl::fromROSMsg(msg, raw);
    for (const auto & point : raw.points) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        pcl::PointXYZI pt;
        pt.x = point.x;
        pt.y = point.y;
        pt.z = point.z;
        pt.intensity = 0.0f;
        cloud->push_back(pt);
      }
    }
    return cloud;
  }

  size_t intensity_bytes = 0;
  if (intensity_dtype == sensor_msgs::msg::PointField::UINT8) {
    intensity_bytes = 1;
  } else if (intensity_dtype == sensor_msgs::msg::PointField::UINT16) {
    intensity_bytes = 2;
  } else if (intensity_dtype == sensor_msgs::msg::PointField::FLOAT64) {
    intensity_bytes = 8;
  } else if (off_intensity >= 0) {
    intensity_bytes = 4;
  }
  const bool read_intensity = intensity_bytes > 0 && fits(off_intensity, intensity_bytes);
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
    float intensity = std::numeric_limits<float>::quiet_NaN();
    if (read_intensity) {
      if (intensity_dtype == sensor_msgs::msg::PointField::FLOAT32) {
        intensity = readPointField<float>(p + off_intensity, msg.is_bigendian);
      } else if (intensity_dtype == sensor_msgs::msg::PointField::FLOAT64) {
        intensity = static_cast<float>(readPointField<double>(p + off_intensity, msg.is_bigendian));
      } else if (intensity_dtype == sensor_msgs::msg::PointField::UINT8) {
        intensity = static_cast<float>(readPointField<uint8_t>(p + off_intensity, msg.is_bigendian));
      } else if (intensity_dtype == sensor_msgs::msg::PointField::UINT16) {
        intensity = static_cast<float>(readPointField<uint16_t>(p + off_intensity, msg.is_bigendian));
      } else if (intensity_dtype == sensor_msgs::msg::PointField::UINT32) {
        intensity = static_cast<float>(readPointField<uint32_t>(p + off_intensity, msg.is_bigendian));
      } else if (intensity_dtype == sensor_msgs::msg::PointField::INT32) {
        intensity = static_cast<float>(readPointField<int32_t>(p + off_intensity, msg.is_bigendian));
      }
      if (!std::isfinite(intensity)) {
        intensity = std::numeric_limits<float>::quiet_NaN();
      }
    }
    pcl::PointXYZI pt;
    pt.x = x;
    pt.y = y;
    pt.z = z;
    pt.intensity = intensity;
    cloud->push_back(pt);
  }
  return cloud;
}

CloudI::Ptr downsample(const CloudI::Ptr & cloud, double leaf)
{
  auto filtered = std::make_shared<CloudI>();
  if (!cloud || cloud->empty() || !std::isfinite(leaf) || leaf <= 0.0) {return filtered;}
  struct Key3
  {
    int64_t x, y, z;
    bool operator==(const Key3 & o) const {return x == o.x && y == o.y && z == o.z;}
  };
  struct Key3Hash
  {
    size_t operator()(const Key3 & k) const
    {
      size_t h = std::hash<int64_t>{}(k.x);
      h ^= std::hash<int64_t>{}(k.y) + 0x9e3779b9 + (h << 6) + (h >> 2);
      h ^= std::hash<int64_t>{}(k.z) + 0x9e3779b9 + (h << 6) + (h >> 2);
      return h;
    }
  };
  struct Acc
  {
    double x{0.0}, y{0.0}, z{0.0};
    size_t count{0};
    double inten_sum{0.0};
    size_t inten_count{0};
  };
  const double inv = 1.0 / leaf;
  std::unordered_map<Key3, Acc, Key3Hash> grid;
  grid.reserve(cloud->size() / 2 + 64);
  for (const auto & p : *cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    const Key3 k{
      static_cast<int64_t>(std::floor(p.x * inv)),
      static_cast<int64_t>(std::floor(p.y * inv)),
      static_cast<int64_t>(std::floor(p.z * inv))};
    auto & a = grid[k];
    a.x += p.x;
    a.y += p.y;
    a.z += p.z;
    ++a.count;
    if (std::isfinite(p.intensity)) {
      a.inten_sum += static_cast<double>(p.intensity);
      ++a.inten_count;
    }
  }
  filtered->reserve(grid.size());
  for (const auto & kv : grid) {
    const auto & a = kv.second;
    pcl::PointXYZI pt;
    pt.x = static_cast<float>(a.x / static_cast<double>(a.count));
    pt.y = static_cast<float>(a.y / static_cast<double>(a.count));
    pt.z = static_cast<float>(a.z / static_cast<double>(a.count));
    pt.intensity = a.inten_count > 0 ?
      static_cast<float>(a.inten_sum / static_cast<double>(a.inten_count)) :
      std::numeric_limits<float>::quiet_NaN();
    filtered->push_back(pt);
  }
  return filtered;
}

}  // namespace

// 订阅 3D 点云与 IMU，执行紧耦合点面 IESKF + 有界关键帧子图里程计。
class LioFrontend : public rclcpp::Node
{
public:
  LioFrontend()
  : Node("lio_frontend"),
    accumulated_(Eigen::Isometry3d::Identity())
  {
    declare_parameter("points_topic", "/points");
    declare_parameter("imu_topic", "/imu");
    declare_parameter("voxel_leaf", 0.15);
    declare_parameter("num_threads", 4);
    declare_parameter("publish_navigation_odom", true);
    declare_parameter("odom_frame", "odom");
    declare_parameter("base_frame", "base_footprint");
    declare_parameter("self_filter_min", std::vector<double>{-0.30, -0.21, -0.05});
    declare_parameter("self_filter_max", std::vector<double>{0.22, 0.21, 0.25});
    declare_parameter("min_registration_height", 0.05);
    declare_parameter("keyframe_translation", 0.4);
    declare_parameter("keyframe_rotation", 0.25);
    declare_parameter("keyframe_max_count", 60);
    declare_parameter("submap_max_keyframes", 10);
    declare_parameter("submap_radius", 8.0);
    declare_parameter("submap_voxel_leaf", 0.2);
    declare_parameter("publish_mapping_keyframes", false);
    declare_parameter("mapping_keyframe_voxel_leaf", 0.1);
    declare_parameter("mapping_keyframe_qos_depth", 100);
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
    declare_parameter("deskew_points", true);
    declare_parameter("max_registration_range", 60.0);
    declare_parameter("max_mapping_range", 60.0);

    voxel_leaf_ = get_parameter("voxel_leaf").as_double();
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
    if (!std::isfinite(voxel_leaf_) || voxel_leaf_ <= 0.0 || num_threads_ < 1) {
      throw std::invalid_argument("Voxel leaf size and threads must be positive");
    }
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
    if (!std::isfinite(max_registration_range_) || max_registration_range_ <= 0.0 ||
      !std::isfinite(max_mapping_range_) || max_mapping_range_ <= 0.0 ||
      !std::isfinite(max_jump_linear_speed_) || max_jump_linear_speed_ <= 0.0 ||
      !std::isfinite(max_jump_angular_speed_) || max_jump_angular_speed_ <= 0.0 ||
      !std::isfinite(max_jump_linear_margin_) || max_jump_linear_margin_ < 0.0 ||
      !std::isfinite(max_jump_angular_margin_) || max_jump_angular_margin_ < 0.0 ||
      !std::isfinite(max_jump_translation_) || max_jump_translation_ <= 0.0 ||
      !std::isfinite(max_jump_rotation_) || max_jump_rotation_ <= 0.0 ||
      !std::isfinite(max_jump_dt_) || max_jump_dt_ <= 0.0 ||
      !std::isfinite(max_jump_z_speed_) || max_jump_z_speed_ < 0.0 ||
      !std::isfinite(max_jump_z_margin_) || max_jump_z_margin_ < 0.0 ||
      !std::isfinite(max_jump_z_) || max_jump_z_ <= 0.0 ||
      mapping_qos_depth < 1)
    {
      throw std::invalid_argument("Jump gate parameters, ranges and QoS depth must be valid");
    }

    const auto max_count = get_parameter("keyframe_max_count").as_int();
    const auto local_count = get_parameter("submap_max_keyframes").as_int();
    if (max_count < 2 || local_count < 1) {
      throw std::invalid_argument("Keyframe counts must be positive; history must hold at least two");
    }
    my_nav2_frontend::KeyframeSubmap::Config submap_config;
    submap_config.translation = get_parameter("keyframe_translation").as_double();
    submap_config.rotation = get_parameter("keyframe_rotation").as_double();
    submap_config.max_keyframes = static_cast<size_t>(max_count);
    submap_config.max_local_keyframes = static_cast<size_t>(local_count);
    submap_config.radius = get_parameter("submap_radius").as_double();
    submap_config.voxel_leaf = get_parameter("submap_voxel_leaf").as_double();
    submap_ = std::make_unique<my_nav2_frontend::KeyframeSubmap>(submap_config);
    submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/frontend/local_submap", rclcpp::QoS(1).transient_local());
    keyframes_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/frontend/keyframes", rclcpp::QoS(1).transient_local());

    if (get_parameter("publish_mapping_keyframes").as_bool()) {
      if (!std::isfinite(mapping_leaf_) || mapping_leaf_ <= 0.0) {
        throw std::invalid_argument("Mapping requires a positive mapping_keyframe_voxel_leaf");
      }
      mapping_pub_ = create_publisher<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/mapping_keyframe",
        rclcpp::QoS(static_cast<size_t>(mapping_qos_depth)).transient_local());
      localization_pub_ = create_publisher<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/localization_scan", 1);
    }

    my_nav2_frontend::LioConfig lio_config;
    lio_config.init_samples = static_cast<int>(declare_parameter(
      "lio_init_samples", static_cast<int64_t>(lio_config.init_samples)));
    const auto initialization = declare_parameter("lio_initialization_mode", "stationary");
    if (initialization != "stationary" && initialization != "moving") {
      throw std::invalid_argument("lio_initialization_mode must be stationary or moving");
    }
    lio_config.moving_initialization = initialization == "moving";
    lio_config.initial_velocity_sigma = declare_parameter(
      "lio_initial_velocity_sigma", lio_config.initial_velocity_sigma);
    lio_init_samples_ = lio_config.init_samples;
    lio_moving_initialization_ = lio_config.moving_initialization;
    lio_config.threads = static_cast<int>(num_threads_);
    lio_config.iterations = declare_parameter("lio_iterations", lio_config.iterations);
    lio_config.min_planes = declare_parameter("lio_min_planes", lio_config.min_planes);
    lio_config.gyro_noise = declare_parameter("lio_gyro_noise", lio_config.gyro_noise);
    lio_config.accel_noise = declare_parameter("lio_accel_noise", lio_config.accel_noise);
    lio_config.gyro_walk = declare_parameter("lio_gyro_walk", lio_config.gyro_walk);
    lio_config.accel_walk = declare_parameter("lio_accel_walk", lio_config.accel_walk);
    lio_config.plane_sigma = declare_parameter("lio_plane_sigma", lio_config.plane_sigma);
    lio_config.neighbor_radius = declare_parameter("lio_neighbor_radius", lio_config.neighbor_radius);
    lio_config.max_residual = declare_parameter("lio_max_residual", lio_config.max_residual);
    lio_config.plane_min_tangent_variance = declare_parameter(
      "lio_plane_min_tangent_variance", lio_config.plane_min_tangent_variance);
    lio_config.plane_max_eigen_ratio = declare_parameter(
      "lio_plane_max_eigen_ratio", lio_config.plane_max_eigen_ratio);
    lio_config.plane_max_normal_variance = declare_parameter(
      "lio_plane_max_normal_variance", lio_config.plane_max_normal_variance);
    lio_config.plane_max_leverage = declare_parameter(
      "lio_plane_max_leverage", lio_config.plane_max_leverage);
    lio_config.enable_complementary_intensity = declare_parameter(
      "lio_enable_complementary_intensity", lio_config.enable_complementary_intensity);
    lio_config.intensity_highpass_cell_size = declare_parameter(
      "lio_intensity_highpass_cell_size", lio_config.intensity_highpass_cell_size);
    lio_config.intensity_sigma = declare_parameter(
      "lio_intensity_sigma", lio_config.intensity_sigma);
    lio_config.intensity_min_r2 = declare_parameter(
      "lio_intensity_min_r2", lio_config.intensity_min_r2);
    lio_config.intensity_min_grad = declare_parameter(
      "lio_intensity_min_grad", lio_config.intensity_min_grad);
    lio_config.intensity_max_grad = declare_parameter(
      "lio_intensity_max_grad", lio_config.intensity_max_grad);
    lio_config.intensity_max_residual = declare_parameter(
      "lio_intensity_max_residual", lio_config.intensity_max_residual);
    lio_config.intensity_comp_thresh = declare_parameter(
      "lio_intensity_comp_thresh", lio_config.intensity_comp_thresh);
    lio_config.intensity_weight_scale = declare_parameter(
      "lio_intensity_weight_scale", lio_config.intensity_weight_scale);
    lio_config.intensity_max_stiffness_ratio = declare_parameter(
      "lio_intensity_max_stiffness_ratio", lio_config.intensity_max_stiffness_ratio);
    lio_enable_complementary_intensity_ = lio_config.enable_complementary_intensity;
    lio_intensity_highpass_cell_size_ = lio_config.intensity_highpass_cell_size;
    redeskew_keyframes_ = declare_parameter("lio_redeskew_keyframes", false);
    lio_ = std::make_unique<my_nav2_frontend::LioFilter>(lio_config);
    matcher_ = std::make_unique<my_nav2_frontend::PlaneMatcher>(lio_config);

    const auto points_topic = get_parameter("points_topic").as_string();
    const auto imu_topic = get_parameter("imu_topic").as_string();

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/lidar_odom", 10);
    if (publish_navigation_odom_) {
      navigation_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    }
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 离线实测包按时间戳逐帧评估，保留短时积压的扫描；实时传感器沿用低延迟模式。
    const bool reliable_replay = declare_parameter("reliable_replay", false);
    rclcpp::QoS points_qos = rclcpp::SensorDataQoS().keep_last(1);
    rclcpp::QoS imu_qos = rclcpp::SensorDataQoS().keep_last(200);
    if (reliable_replay) {
      points_qos.reliable().keep_last(10);
      imu_qos.reliable();
    }

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, imu_qos,
      std::bind(&LioFrontend::onImu, this, std::placeholders::_1));
    points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      points_topic, points_qos,
      std::bind(&LioFrontend::onCloud, this, std::placeholders::_1));
    dynamic_clusters_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      declare_parameter("dynamic_clusters_topic", "/dynamic_clusters"), 5,
      std::bind(&LioFrontend::onDynamicClusters, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "IESKF frontend listening to %s and %s (init_samples=%d, mode=%s, deskew=%s, "
      "comp_intensity=%s, nav_odom=%s)",
      points_topic.c_str(), imu_topic.c_str(), lio_init_samples_,
      lio_moving_initialization_ ? "moving" : "stationary",
      deskew_points_ ? "true" : "false",
      lio_enable_complementary_intensity_ ? "enabled" : "disabled",
      publish_navigation_odom_ ? "enabled" : "disabled");
  }

private:
  struct PreparedScan
  {
    sensor_msgs::msg::PointCloud2::SharedPtr message;
    CloudI::Ptr cloud;
    std::vector<double> times;
    int64_t begin_ns;
    int64_t end_ns;
  };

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

  template<typename PointT>
  std::shared_ptr<pcl::PointCloud<PointT>> stripDynamicPoints(
    const std::shared_ptr<pcl::PointCloud<PointT>> & input,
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
    auto filtered = std::make_shared<pcl::PointCloud<PointT>>();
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
    if (msg->header.frame_id.empty() ||
      msg->angular_velocity_covariance[0] < 0.0 ||
      msg->linear_acceleration_covariance[0] < 0.0)
    {
      return;
    }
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
    const auto & a = msg->linear_acceleration;
    const int64_t imu_ns = rclcpp::Time(msg->header.stamp).nanoseconds() + imu_time_offset_ns_;
    if (!lio_->addImu({imu_ns, {w.x, w.y, w.z}, {a.x, a.y, a.z}})) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "IESKF skipped invalid or out-of-order IMU measurement");
      return;
    }
    drainClouds();
  }

  bool deskewCloud(const PreparedScan & scan, CloudI & cloud)
  {
    if (scan.times.empty()) {return true;}
    const auto [first, last] = std::minmax_element(scan.times.begin(), scan.times.end());
    const double span = *last - *first;
    constexpr int kBins = 64;
    const int64_t reference_ns = rclcpp::Time(scan.message->header.stamp).nanoseconds();
    std::array<Eigen::Vector3d, kBins + 1> translations;
    std::array<Eigen::Quaterniond, kBins + 1> rotations;
    if (!lio_->prepareDeskew(scan.begin_ns, scan.end_ns)) {return false;}
    for (int b = 0; b <= kBins; ++b) {
      const double t_rel = *first + span * (static_cast<double>(b) / kBins);
      const int64_t point_ns = reference_ns + std::llround(t_rel * 1e9);
      const auto transform = lio_->relativeLidarPose(point_ns);
      if (!transform) {return false;}
      translations[b] = transform->translation();
      rotations[b] = Eigen::Quaterniond(transform->rotation());
    }
    // Interpolate the time lookup table instead of rounding a return to a bin.
    for (size_t i = 0; i < cloud.size(); ++i) {
      const double index = span > 0.0 ?
        std::clamp((scan.times[i] - *first) * kBins / span, 0.0, double(kBins)) : 0.0;
      const int b = std::min(int(index), kBins - 1);
      const double fraction = index - b;
      const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
      const Eigen::Vector3d q = rotations[b].slerp(fraction, rotations[b + 1]) * p +
        (1.0 - fraction) * translations[b] + fraction * translations[b + 1];
      cloud[i].x = static_cast<float>(q.x());
      cloud[i].y = static_cast<float>(q.y());
      cloud[i].z = static_cast<float>(q.z());
    }
    RCLCPP_INFO_ONCE(get_logger(),
      "IMU deskew with signed point offsets [%.3f, %.3f] ms relative to cloud header",
      *first * 1000.0, *last * 1000.0);
    return true;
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
    // 外参从静态 TF 树获取，不直接将雷达位置当作底盘位置。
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
    if (msg->header.frame_id != lidar_frame_ || (have_previous_ && stamp <= previous_stamp_)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Ignoring cloud with a changed frame or non-increasing timestamp");
      return;
    }
    const Eigen::Isometry3d imu_lidar = base_to_imu_.inverse() * base_to_lidar_;
    if (!lio_->predict(stamp.nanoseconds(), imu_lidar)) {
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
      if (redeskew_keyframes_) {
        cloud = std::make_shared<CloudI>(*cloud);
      }
      if (!deskewCloud(scan, *cloud)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Incomplete IMU coverage for scan deskew");
        return;
      }
    }

    using MappingCloud = pcl::PointCloud<pcl::PointXYZ>;
    struct ExtractedClouds
    {
      CloudI::Ptr registration;
      MappingCloud::Ptr mapping;
      bool has_intensity{false};
    };
    const auto extractClouds = [&](const CloudI::Ptr & input) {
        bool has_intensity = false;
        if (lio_enable_complementary_intensity_) {
          has_intensity = my_nav2_frontend::applySmoothHighPassIntensity(
            *input, lio_intensity_highpass_cell_size_);
        }
        auto registration = std::make_shared<CloudI>();
        auto mapping = mapping_pub_ ? std::make_shared<MappingCloud>() : nullptr;
        registration->reserve(input->size());
        const double max_reg_r2 = max_registration_range_ * max_registration_range_;
        const double max_map_r2 = max_mapping_range_ * max_mapping_range_;
        for (const auto & point : *input) {
          const double r2 = static_cast<double>(point.x) * point.x +
            static_cast<double>(point.y) * point.y + static_cast<double>(point.z) * point.z;
          const Eigen::Vector3d base = base_to_lidar_ *
            Eigen::Vector3d(point.x, point.y, point.z);
          if (mapping && r2 <= max_map_r2) {
            mapping->push_back(pcl::PointXYZ(point.x, point.y, point.z));
          }
          if (r2 > max_reg_r2 || base.z() < min_registration_height_) {continue;}
          registration->push_back(point);
        }
        if (registration->size() >= 50) {
          registration = downsample(registration, voxel_leaf_);
        }
        return ExtractedClouds{registration, mapping, has_intensity};
      };
    auto extracted = extractClouds(cloud);
    cloud = extracted.registration;
    auto mapping_cloud = extracted.mapping;
    bool has_intensity = extracted.has_intensity;
    if (cloud->size() < 50) {return;}

    if (!have_previous_) {
      lio_->commit();
      Eigen::Isometry3d gravity_level = Eigen::Isometry3d::Identity();
      double tilt_deg = 0.0;
      const Eigen::Vector3d gravity_base0 = base_to_lidar_.linear() * lio_->gravity();
      if (gravity_base0.norm() > 1e-6) {
        const Eigen::Vector3d up_base0 = (-gravity_base0).normalized();
        gravity_level.linear() = Eigen::Quaterniond::FromTwoVectors(
          up_base0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        tilt_deg = std::acos(std::clamp(up_base0.z(), -1.0, 1.0)) * 180.0 / M_PI;
      }
      world_to_odom_ = gravity_level * base_to_lidar_;
      RCLCPP_INFO(get_logger(),
        "IESKF initialized at %.6f (%s), gyro bias norm %.6f rad/s, odom gravity tilt %.2f deg",
        stamp.seconds(), lio_moving_initialization_ ? "moving" : "stationary",
        lio_->state().bg.norm(), tilt_deg);
      have_previous_ = true;
      previous_stamp_ = stamp;
      if (submap_->addIfNeeded(cloud, accumulated_, stamp.nanoseconds(), has_intensity)) {
        publishMappingKeyframe(mapping_cloud, msg->header.stamp);
      }
      submap_->target(accumulated_.translation());
      publishSubmap(msg->header.stamp);
      publish(msg->header.stamp, accumulated_);
      return;
    }

    const double dt = (stamp - previous_stamp_).seconds();
    const auto guess = lio_->lidarPose();
    const auto target = submap_->target(guess.translation());
    const Eigen::Isometry3d sensor_guess = world_to_odom_ * guess;
    const auto source = stripDynamicPoints(
      cloud, sensor_guess,
      (sensor_guess * base_to_lidar_.inverse()).translation().z(), stamp);
    if (!matcher_->correct(*lio_, *source, target, imu_lidar, has_intensity)) {
      RCLCPP_WARN(get_logger(), "IESKF rejected plane update (%d constraints)",
        lio_->lastPlanes().count);
      return;
    }
    const Eigen::Isometry3d candidate = lio_->lidarPose();
    const Eigen::Isometry3d delta = accumulated_.inverse() * candidate;
    if (!candidate.matrix().allFinite() || !delta.matrix().allFinite()) {
      RCLCPP_WARN(get_logger(), "Reject non-finite IESKF transform");
      return;
    }

    const double effective_dt = std::min(std::max(dt, 0.0), max_jump_dt_);
    const double max_step = std::min(
      max_jump_translation_, max_jump_linear_speed_ * effective_dt + max_jump_linear_margin_);
    const double max_turn = std::min(
      max_jump_rotation_, max_jump_angular_speed_ * effective_dt + max_jump_angular_margin_);
    const double step = delta.translation().norm();
    const double turn = Eigen::AngleAxisd(delta.rotation()).angle();
    if (step > max_step || std::abs(turn) > max_turn) {
      RCLCPP_WARN(
        get_logger(),
        "Reject ieskf step %.3f m (limit %.3f m), %.3f rad (limit %.3f rad) over dt=%.3f s",
        step, max_step, turn, max_turn, dt);
      return;
    }
    if (max_jump_z_speed_ > 0.0) {
      const Eigen::Isometry3d prev_base = world_to_odom_ * accumulated_ * base_to_lidar_.inverse();
      const Eigen::Isometry3d cand_base = world_to_odom_ * candidate * base_to_lidar_.inverse();
      const double dz = std::abs(cand_base.translation().z() - prev_base.translation().z());
      const double max_step_z = std::min(
        max_jump_z_, max_jump_z_speed_ * effective_dt + max_jump_z_margin_);
      if (dz > max_step_z) {
        RCLCPP_WARN(
          get_logger(),
          "Reject ieskf vertical Z jump %.3f m (limit %.3f m) over dt=%.3f s",
          dz, max_step_z, dt);
        return;
      }
    }

    // The lidar correction can change velocity and IMU biases. Reconstruct
    // a keyframe from those posterior values before fusing it into the map.
    // The already-consumed plane residuals are not applied a second time.
    if (redeskew_keyframes_ && deskew_points_ && !scan.times.empty() &&
      submap_->needsKeyframe(candidate, stamp.nanoseconds()))
    {
      auto refined = std::make_shared<CloudI>(*scan.cloud);
      if (deskewCloud(scan, *refined)) {
        auto refined_extracted = extractClouds(refined);
        if (refined_extracted.registration->size() >= 50) {
          cloud = refined_extracted.registration;
          mapping_cloud = refined_extracted.mapping;
          has_intensity = refined_extracted.has_intensity;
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
    const auto & photo = lio_->lastPhoto();
    const auto & state = lio_->state();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "IESKF planes=%d photo=%d geom_r=%.3f rms=%.4f m speed=%.3f m/s |bg|=%.5f rad/s |ba|=%.4f m/s^2",
      planes.count, photo.count, lio_->lastGeomRatio(),
      std::sqrt(planes.squared_error / planes.count), state.velocity.norm(),
      state.bg.norm(), state.ba.norm());

    accumulated_ = candidate;
    const Eigen::Isometry3d sensor_pose = publish_navigation_odom_ ?
      world_to_odom_ * accumulated_ : accumulated_;
    const double base_z = publish_navigation_odom_ ?
      (world_to_odom_ * accumulated_ * base_to_lidar_.inverse()).translation().z() : 0.0;
    auto static_cloud = stripDynamicPoints(cloud, sensor_pose, base_z, stamp);
    const bool is_keyframe = submap_->addIfNeeded(
      static_cloud, accumulated_, stamp.nanoseconds(), has_intensity);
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
    publish(msg->header.stamp, accumulated_);
    previous_stamp_ = stamp;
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
    // cloud 是雷达点，所以只左乘 world_to_odom_；不能使用底盘位姿的 world_to_odom_*T*E^-1。
    const Eigen::Isometry3d sensor_pose = publish_navigation_odom_ ?
      world_to_odom_ * accumulated_ : accumulated_;
    keyframe.pose = tf2::toMsg(sensor_pose);
    // Only original returns can supply clearance evidence in the backend.
    pcl::toROSMsg(*dynamic_voxel_mapping::measuredVoxelSample(*cloud, mapping_leaf_), keyframe.cloud);
    keyframe.cloud.header.stamp = stamp;
    keyframe.cloud.header.frame_id = lidar_frame_;
    last_mapping_stamp_ = rclcpp::Time(stamp).nanoseconds();
    (is_keyframe ? mapping_pub_ : localization_pub_)->publish(keyframe);
  }

  void publishSubmap(const builtin_interfaces::msg::Time & stamp)
  {
    const bool changed = published_revision_ != submap_->revision();
    if (!changed && (rclcpp::Time(stamp) - rclcpp::Time(submap_message_.header.stamp)).seconds() < 1.0) {
      return;
    }
    if (changed) {
      const auto target = submap_->target(accumulated_.translation());
      CloudI visible;
      if (publish_navigation_odom_) {
        // 初始雷达系 -> 重力调平的底盘原点 odom 系；与导航 odom 原点一致，不额外发布 TF。
        pcl::transformPointCloud(*target, visible, world_to_odom_.matrix().cast<float>());
      } else {
        visible = *target;
      }
      for (auto & p : visible) {
        if (!std::isfinite(p.intensity)) {p.intensity = 0.0f;}
      }
      pcl::toROSMsg(visible, submap_message_);
      submap_message_.header.frame_id = publish_navigation_odom_ ? odom_frame_ : "lidar_odom";
      keyframes_message_.poses.clear();
      for (const auto & frame : submap_->keyframes()) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = submap_message_.header.frame_id;
        pose.header.stamp = rclcpp::Time(frame.stamp_ns, RCL_ROS_TIME);
        const Eigen::Isometry3d visible_pose = publish_navigation_odom_ ?
          world_to_odom_ * frame.pose * base_to_lidar_.inverse() : frame.pose;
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

  void publish(const builtin_interfaces::msg::Time & stamp, const Eigen::Isometry3d & pose)
  {
    const geometry_msgs::msg::Pose pose_msg = tf2::toMsg(pose);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "lidar_odom";
    odom.child_frame_id = "lidar_base";
    odom.pose.pose = pose_msg;
    odom_pub_->publish(odom);

    // odom 原点是首帧底盘原点，姿态按初始重力调平 (+Z 严格竖直向上)。
    const Eigen::Isometry3d base_pose = world_to_odom_ * pose * base_to_lidar_.inverse();
    if (publish_navigation_odom_) {
      odom.header.frame_id = odom_frame_;
      odom.child_frame_id = base_frame_;
      odom.pose.pose = tf2::toMsg(base_pose);
      const auto body = lio_->bodyEstimate(world_to_odom_, base_to_imu_.inverse());
      odom.twist.twist.linear.x = body.twist[0];
      odom.twist.twist.linear.y = body.twist[1];
      odom.twist.twist.linear.z = body.twist[2];
      odom.twist.twist.angular.x = body.twist[3];
      odom.twist.twist.angular.y = body.twist[4];
      odom.twist.twist.angular.z = body.twist[5];
      for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) {
          odom.pose.covariance[6 * r + c] = body.pose_cov(r, c);
          odom.twist.covariance[6 * r + c] = body.twist_cov(r, c);
        }
      }
      navigation_odom_pub_->publish(odom);
    }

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
  int64_t num_threads_{4};
  bool publish_navigation_odom_{true};
  bool have_extrinsic_{false};
  bool have_previous_{false};
  std::string odom_frame_;
  std::string base_frame_;
  std::string lidar_frame_;
  std::string imu_frame_;
  Eigen::Isometry3d base_to_imu_{Eigen::Isometry3d::Identity()};
  std::unique_ptr<my_nav2_frontend::LioFilter> lio_;
  std::unique_ptr<my_nav2_frontend::PlaneMatcher> matcher_;
  std::deque<PreparedScan> pending_;
  std::string point_time_unit_;
  int64_t imu_time_offset_ns_{0};
  int lio_init_samples_{150};
  bool lio_moving_initialization_{false};
  bool lio_enable_complementary_intensity_{true};
  double lio_intensity_highpass_cell_size_{0.75};
  bool deskew_points_{true};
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
  std::unique_ptr<my_nav2_frontend::KeyframeSubmap> submap_;
  uint64_t published_revision_{0};
  sensor_msgs::msg::PointCloud2 submap_message_;
  nav_msgs::msg::Path keyframes_message_;

  Eigen::Isometry3d accumulated_;
  Eigen::Isometry3d base_to_lidar_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d world_to_odom_{Eigen::Isometry3d::Identity()};
  rclcpp::Time previous_stamp_{0, 0, RCL_ROS_TIME};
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
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr dynamic_clusters_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LioFrontend>());
  rclcpp::shutdown();
  return 0;
}
