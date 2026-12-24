#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "my_nav2_costmap/static_dynamic_filter.hpp"

namespace my_nav2_costmap
{

class DynamicPointFilterNode : public rclcpp::Node
{
public:
  DynamicPointFilterNode()
  : Node("dynamic_point_filter")
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    const auto points_topic = declare_parameter<std::string>("points_topic", "/points");
    const auto scan_topic = declare_parameter<std::string>("scan_topic", "/scan");
    const auto static_points_topic =
      declare_parameter<std::string>("static_points_topic", "/static_points");
    const auto dynamic_points_topic =
      declare_parameter<std::string>("dynamic_points_topic", "/dynamic_points");
    const auto static_scan_topic =
      declare_parameter<std::string>("static_scan_topic", "/static_scan");
    const auto clusters_topic =
      declare_parameter<std::string>("dynamic_clusters_topic", "/dynamic_clusters");
    const auto markers_topic =
      declare_parameter<std::string>("dynamic_markers_topic", "/dynamic_markers");
    scan_extra_margin_ = declare_parameter("scan_extra_margin", 0.10);

    StaticDynamicFilter::Config cfg;
    cfg.voxel_xy = declare_parameter("voxel_xy", 0.12);
    cfg.voxel_z = declare_parameter("voxel_z", 0.16);
    cfg.cluster_cell_xy = declare_parameter("cluster_cell_xy", 0.14);
    cfg.min_cluster_z = declare_parameter("min_cluster_z", 0.14);
    cfg.max_cluster_z = declare_parameter("max_cluster_z", 1.50);
    cfg.dynamic_mask_min_z = declare_parameter("dynamic_mask_min_z", 0.03);
    cfg.min_range = declare_parameter("min_range", 0.30);
    cfg.max_range = declare_parameter("max_range", 4.0);
    cfg.free_ray_max_range = declare_parameter("free_ray_max_range", 5.0);
    cfg.free_ray_clearance = declare_parameter("free_ray_clearance", 0.35);
    cfg.ray_stride = static_cast<int>(declare_parameter("ray_stride", 1));
    cfg.min_free_count = static_cast<int>(declare_parameter("min_free_count", 5));
    cfg.min_cluster_points = static_cast<int>(declare_parameter("min_cluster_points", 8));
    cfg.max_cluster_diameter = declare_parameter("max_cluster_diameter", 0.85);
    cfg.min_seed_fraction = declare_parameter("min_seed_fraction", 0.50);
    cfg.track_match_distance = declare_parameter("track_match_distance", 0.45);
    cfg.track_confirm_speed = declare_parameter("track_confirm_speed", 0.16);
    cfg.track_confirm_displacement = declare_parameter("track_confirm_displacement", 0.40);
    cfg.track_confirm_frames = static_cast<int>(declare_parameter("track_confirm_frames", 3));
    cfg.track_hold_time = declare_parameter("track_hold_time", 2.5);
    cfg.track_lost_timeout = declare_parameter("track_lost_timeout", 0.60);
    cfg.cluster_padding = declare_parameter("cluster_padding", 0.12);
    cfg.map_window_radius = declare_parameter("map_window_radius", 10.0);
    cfg.filter_self_box = declare_parameter("filter_self_box", true);
    const auto self_min = declare_parameter(
      "self_filter_min", std::vector<double>{-0.32, -0.23, -0.30});
    const auto self_max = declare_parameter(
      "self_filter_max", std::vector<double>{0.18, 0.23, 0.40});
    if (self_min.size() == 3 && self_max.size() == 3) {
      cfg.self_min = Eigen::Vector3d(self_min[0], self_min[1], self_min[2]);
      cfg.self_max = Eigen::Vector3d(self_max[0], self_max[1], self_max[2]);
    }
    const bool reliable_replay = declare_parameter("reliable_replay", false);
    tf_wait_timeout_ = std::max(0.0, declare_parameter("tf_wait_timeout", 0.05));
    filter_ = std::make_unique<StaticDynamicFilter>(cfg);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 使用 Reliable QoS 发布，同时兼容 BestEffort 与 Reliable 订阅者（slam_toolbox / AMCL / Costmap / RViz）
    const auto pub_qos = rclcpp::QoS(5).reliable();
    static_points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(static_points_topic, pub_qos);
    dynamic_points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(dynamic_points_topic, pub_qos);
    static_scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(static_scan_topic, pub_qos);
    clusters_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(clusters_topic, pub_qos);
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(markers_topic, pub_qos);

    rclcpp::QoS points_qos = rclcpp::SensorDataQoS().keep_last(1);
    if (reliable_replay) {
      points_qos.reliable().keep_last(10);
    }
    points_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      points_topic, points_qos,
      std::bind(&DynamicPointFilterNode::onCloud, this, std::placeholders::_1));
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&DynamicPointFilterNode::onScan, this, std::placeholders::_1));

    // The odometry publisher may need IMU samples from the end of this scan.
    // Never block /clock or the subscription waiting on a future transform.
    tf_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] {drainPending();});
    RCLCPP_INFO(
      get_logger(),
      "DynamicPointFilter listening on %s & %s -> publishing %s, %s, %s, %s",
      points_topic.c_str(), scan_topic.c_str(), static_points_topic.c_str(),
      dynamic_points_topic.c_str(), static_scan_topic.c_str(), clusters_topic.c_str());
  }

  ~DynamicPointFilterNode() override
  {
    std::cout << "[Dynamic TF summary] matched=" << matched_ << " skipped=" << skipped_
              << " pending=" << pending_.size() << std::endl;
  }

private:
  static sensor_msgs::msg::PointCloud2 buildCloud(
    const std_msgs::msg::Header & header,
    const std::vector<Eigen::Vector3d> & points)
  {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header = header;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(points.size());
    msg.is_dense = true;
    msg.is_bigendian = false;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    if (points.empty()) {return msg;}
    sensor_msgs::PointCloud2Iterator<float> ox(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> oy(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> oz(msg, "z");
    for (const auto & p : points) {
      *ox = static_cast<float>(p.x());
      *oy = static_cast<float>(p.y());
      *oz = static_cast<float>(p.z());
      ++ox;
      ++oy;
      ++oz;
    }
    return msg;
  }

  using PointCloud = sensor_msgs::msg::PointCloud2;
  using Clock = std::chrono::steady_clock;
  struct Pending
  {
    PointCloud::SharedPtr cloud;
    Clock::time_point queued;
  };

  void onCloud(PointCloud::SharedPtr msg)
  {
    if (msg->header.frame_id.empty() || msg->data.empty()) {return;}
    if (pending_.size() >= 16) {passThrough();}
    pending_.push_back({std::move(msg), Clock::now()});
    drainPending();
  }

  void passThrough()
  {
    const auto msg = pending_.front().cloud;
    pending_.pop_front();
    ++skipped_;
    static_points_pub_->publish(*msg);
    dynamic_points_pub_->publish(buildCloud(msg->header, {}));
    geometry_msgs::msg::PoseArray empty;
    empty.header.frame_id = odom_frame_;
    empty.header.stamp = msg->header.stamp;
    clusters_pub_->publish(empty);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
      "No time-aligned TF for cloud, skipping dynamic classification (total=%zu)", skipped_);
  }

  void drainPending()
  {
    while (!pending_.empty()) {
      const auto msg = pending_.front().cloud;
      const rclcpp::Time stamp(msg->header.stamp);
      // Zero means "latest" in tf2 and is not evidence at this scan's stamp.
      if (stamp.nanoseconds() == 0) {passThrough(); continue;}
      Eigen::Isometry3d odom_from_sensor, base_from_sensor;
      try {
        odom_from_sensor = tf2::transformToEigen(tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, stamp));
        base_from_sensor = tf2::transformToEigen(tf_buffer_->lookupTransform(
          base_frame_, msg->header.frame_id, stamp));
      } catch (const tf2::TransformException &) {
        const auto age = std::chrono::duration<double>(Clock::now() - pending_.front().queued);
        if (age.count() < tf_wait_timeout_) {return;}
        passThrough();
        continue;
      }
      pending_.pop_front();
      ++matched_;
      processCloud(msg, odom_from_sensor, base_from_sensor);
    }
  }

  void processCloud(
    const PointCloud::SharedPtr & msg, const Eigen::Isometry3d & odom_from_sensor,
    const Eigen::Isometry3d & base_from_sensor)
  {
    const rclcpp::Time stamp(msg->header.stamp);
    const size_t total = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(total);
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      pts.emplace_back(static_cast<double>(*ix), static_cast<double>(*iy), static_cast<double>(*iz));
    }

    FilterResult result;
    {
      std::lock_guard<std::mutex> lock(filter_mutex_);
      result = filter_->processScan(
        stamp.seconds(), odom_from_sensor, pts, &base_from_sensor);
    }

    std::vector<Eigen::Vector3d> static_pts;
    std::vector<Eigen::Vector3d> dynamic_pts;
    static_pts.reserve(pts.size());
    dynamic_pts.reserve(512);
    for (size_t i = 0; i < pts.size(); ++i) {
      if (!pts[i].allFinite()) {
        continue;
      }
      if (result.is_dynamic[i]) {
        dynamic_pts.push_back(pts[i]);
      } else {
        static_pts.push_back(pts[i]);
      }
    }

    static_points_pub_->publish(buildCloud(msg->header, static_pts));
    dynamic_points_pub_->publish(buildCloud(msg->header, dynamic_pts));

    geometry_msgs::msg::PoseArray clusters_msg;
    clusters_msg.header.stamp = msg->header.stamp;
    clusters_msg.header.frame_id = odom_frame_;
    clusters_msg.poses.reserve(result.dynamic_clusters.size());
    for (const auto & dc : result.dynamic_clusters) {
      geometry_msgs::msg::Pose p;
      p.position.x = dc.cx;
      p.position.y = dc.cy;
      p.position.z = dc.radius;
      // 约定：orientation.x/y 携带 odom 系平面速度 (vx, vy)，供局部代价地图做恒速前向安全包络预测
      p.orientation.x = dc.vx;
      p.orientation.y = dc.vy;
      p.orientation.z = 0.0;
      p.orientation.w = 1.0;
      clusters_msg.poses.push_back(p);
    }
    clusters_pub_->publish(clusters_msg);
    publishMarkers(msg->header.stamp, result.dynamic_clusters);

    if (!result.dynamic_clusters.empty()) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "DynamicPointFilter: %zu tracked dynamic clusters (%zu dynamic pts, %zu static pts)",
        result.dynamic_clusters.size(), dynamic_pts.size(), static_pts.size());
    }
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    sensor_msgs::msg::LaserScan out = *msg;
    Eigen::Isometry3d odom_from_scan = Eigen::Isometry3d::Identity();
    bool have_tf = false;
    try {
      const rclcpp::Time stamp(msg->header.stamp);
      if (stamp.nanoseconds() != 0) {
        odom_from_scan = tf2::transformToEigen(tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, stamp));
        have_tf = true;
      }
    } catch (const tf2::TransformException &) {
      have_tf = false;
    }

    if (have_tf) {
      std::lock_guard<std::mutex> lock(filter_mutex_);
      if (!filter_->activeDynamicClusters().empty()) {
        for (size_t i = 0; i < out.ranges.size(); ++i) {
          const float r = out.ranges[i];
          if (!std::isfinite(r) || r < out.range_min || r > out.range_max) {
            continue;
          }
          const double angle = out.angle_min + static_cast<double>(i) * out.angle_increment;
          const Eigen::Vector3d wp = odom_from_scan *
            Eigen::Vector3d(r * std::cos(angle), r * std::sin(angle), 0.0);
          if (filter_->isPointInDynamicCluster(wp.x(), wp.y(), scan_extra_margin_)) {
            // 置为 0（< slam_toolbox min_laser_range），令 SLAM/AMCL 忽略该动态光束且不误清其背后静态墙
            out.ranges[i] = 0.0f;
          }
        }
      }
    }

    static_scan_pub_->publish(out);
  }

  void publishMarkers(
    const builtin_interfaces::msg::Time & stamp,
    const std::vector<DynamicCluster> & clusters)
  {
    if (markers_pub_->get_subscription_count() == 0) {
      return;
    }
    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker del;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(del);

    int id = 0;
    for (const auto & dc : clusters) {
      visualization_msgs::msg::Marker cyl;
      cyl.header.stamp = stamp;
      cyl.header.frame_id = odom_frame_;
      cyl.ns = "dynamic_clusters";
      cyl.id = id++;
      cyl.type = visualization_msgs::msg::Marker::CYLINDER;
      cyl.action = visualization_msgs::msg::Marker::ADD;
      cyl.pose.position.x = dc.cx;
      cyl.pose.position.y = dc.cy;
      cyl.pose.position.z = dc.cz;
      cyl.pose.orientation.w = 1.0;
      cyl.scale.x = 2.0 * (dc.radius + 0.05);
      cyl.scale.y = 2.0 * (dc.radius + 0.05);
      cyl.scale.z = 1.36;
      cyl.color.r = 1.0f;
      cyl.color.g = 0.35f;
      cyl.color.b = 0.05f;
      cyl.color.a = 0.35f;
      arr.markers.push_back(cyl);

      const double speed = std::hypot(dc.vx, dc.vy);
      if (speed > 0.08) {
        visualization_msgs::msg::Marker arrow;
        arrow.header = cyl.header;
        arrow.ns = "dynamic_velocity";
        arrow.id = id++;
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.action = visualization_msgs::msg::Marker::ADD;
        geometry_msgs::msg::Point p0;
        p0.x = dc.cx;
        p0.y = dc.cy;
        p0.z = dc.cz + 0.75;
        geometry_msgs::msg::Point p1;
        p1.x = dc.cx + dc.vx * 1.0;
        p1.y = dc.cy + dc.vy * 1.0;
        p1.z = dc.cz + 0.75;
        arrow.points.push_back(p0);
        arrow.points.push_back(p1);
        arrow.scale.x = 0.05;
        arrow.scale.y = 0.10;
        arrow.scale.z = 0.12;
        arrow.color.r = 1.0f;
        arrow.color.g = 0.85f;
        arrow.color.b = 0.1f;
        arrow.color.a = 0.95f;
        arr.markers.push_back(arrow);
      }
    }
    markers_pub_->publish(arr);
  }

  std::string odom_frame_;
  std::string base_frame_;
  double scan_extra_margin_{0.10};
  double tf_wait_timeout_{0.05};
  size_t matched_{0}, skipped_{0};
  std::deque<Pending> pending_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  std::unique_ptr<StaticDynamicFilter> filter_;
  std::mutex filter_mutex_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr static_points_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_points_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr static_scan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr clusters_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
};

}  // namespace my_nav2_costmap

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<my_nav2_costmap::DynamicPointFilterNode>());
  rclcpp::shutdown();
  return 0;
}
