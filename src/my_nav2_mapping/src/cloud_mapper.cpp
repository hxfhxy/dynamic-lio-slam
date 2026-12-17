#include "my_nav2_mapping/mapping_session.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include "my_nav2_interfaces/msg/mapping_keyframe.hpp"
#include "my_nav2_interfaces/srv/map_file.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace my_nav2_mapping
{
class CloudMapper : public rclcpp::Node
{
public:
  CloudMapper() : Node("cloud_mapper")
  {
    frame_ = declare_parameter<std::string>("map_frame", "odom");
    const double leaf = declare_parameter("map_voxel_leaf", 0.1);
    const int64_t limit = declare_parameter("max_voxels", 2000000);
    const double rate = declare_parameter("publish_rate", 1.0);
    const auto archive = declare_parameter<std::string>("archive_directory", "");
    const auto load = declare_parameter<std::string>("load_path", "");
    const bool remove_dynamic = declare_parameter("remove_dynamic_voxels", true);
    const int64_t min_voxel_points = declare_parameter("min_voxel_points", 1);

    const bool enable_loop_closure = declare_parameter("enable_loop_closure", false);
    LoopClosureConfig loop_cfg;
    loop_cfg.min_keyframe_gap = static_cast<size_t>(std::max<int64_t>(
      1, declare_parameter("loop_min_keyframe_gap", 30)));
    loop_cfg.min_travel_distance = declare_parameter("loop_min_travel_distance", 35.0);
    loop_cfg.cooldown_keyframes = static_cast<size_t>(std::max<int64_t>(
      1, declare_parameter("loop_cooldown_keyframes", 8)));
    loop_cfg.search_radius_xy = declare_parameter("loop_search_radius_xy", 18.0);
    loop_cfg.submap_half_window = static_cast<int>(declare_parameter("loop_submap_half_window", 5));
    loop_cfg.sc_max_range = declare_parameter("loop_sc_max_range", 45.0);
    loop_cfg.sc_max_distance = declare_parameter("loop_sc_max_distance", 0.45);
    loop_cfg.sc_global_max_distance = declare_parameter("loop_sc_global_max_distance", 0.20);
    loop_cfg.enable_sc_global_recall = declare_parameter("loop_enable_sc_global_recall", false);
    loop_cfg.gicp_voxel_leaf = declare_parameter("loop_gicp_voxel_leaf", 0.35);
    loop_cfg.gicp_max_correspondence_distance =
      declare_parameter("loop_gicp_max_correspondence_distance", 2.5);
    loop_cfg.verify_inlier_distance = declare_parameter("loop_verify_inlier_distance", 0.80);
    loop_cfg.min_inlier_ratio = declare_parameter("loop_min_inlier_ratio", 0.62);
    loop_cfg.max_fitness_rmse = declare_parameter("loop_max_fitness_rmse", 0.30);

    PoseGraphOptions pgo_opts;
    pgo_opts.max_iterations = static_cast<int>(declare_parameter("pgo_max_iterations", 25));
    pgo_opts.huber_delta = declare_parameter("loop_huber_delta", 2.0);

    if (limit < 1 || !std::isfinite(rate) || rate <= 0 || frame_.empty() || min_voxel_points < 1) {
      throw std::invalid_argument("Invalid mapper capacity, publishing rate, min_voxel_points or frame");
    }
    max_points_ = static_cast<size_t>(limit);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/mapping/map", rclcpp::QoS(1).transient_local());
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/mapping/trajectory", rclcpp::QoS(1).transient_local());
    loop_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/mapping/loop_edges", rclcpp::QoS(1).transient_local());
    if (load.empty()) {
      session_ = std::make_unique<MappingSession>(
        frame_, leaf, max_points_, archive, remove_dynamic,
        static_cast<uint64_t>(min_voxel_points), enable_loop_closure, loop_cfg, pgo_opts);
      input_ = create_subscription<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/mapping_keyframe", rclcpp::QoS(200).transient_local(),
        std::bind(&CloudMapper::onKeyframe, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "3D mapping in %s (loop_closure=%s); keyframes archived at %s",
        frame_.c_str(), enable_loop_closure ? "ON" : "OFF", session_->directory().c_str());
    } else {
      data_ = loadMap(load, frame_, max_points_);
      loaded_ = true;
      cache_dirty_ = true;
      RCLCPP_INFO(get_logger(), "Loaded %zu points in %s; viewing only (no relocalization)",
        data_.cloud->size(), data_.frame.c_str());
    }
    io_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    save_ = create_service<my_nav2_interfaces::srv::MapFile>("/mapping/save_map",
      [this](const std::shared_ptr<my_nav2_interfaces::srv::MapFile::Request> request,
      std::shared_ptr<my_nav2_interfaces::srv::MapFile::Response> response) {
        try {
          MapData snapshot;
          std::filesystem::path destination(request->path);
          {
            std::lock_guard<std::mutex> lock(state_mutex_);
            snapshot = loaded_ ? data_ : session_->data();
            if (destination.empty()) {
              if (!session_) {throw std::invalid_argument("Specify a new snapshot directory");}
              destination = session_->directory() / "snapshots" /
                ("map_" + std::to_string(snapshot.keyframes.size()));
            }
          }
          // 快照数据独立；压缩 / 复制在单独回调组执行，不阻塞新关键帧融合。
          response->message = saveSnapshot(snapshot, destination).string();
          response->success = true;
          response->points = snapshot.cloud->size();
          response->keyframes = snapshot.keyframes.size();
          RCLCPP_INFO(get_logger(), "Saved %zu points and %zu keyframes to %s",
            snapshot.cloud->size(), snapshot.keyframes.size(), response->message.c_str());
        } catch (const std::exception & ex) {response->message = ex.what();}
      }, rmw_qos_profile_services_default, io_group_);
    load_ = create_service<my_nav2_interfaces::srv::MapFile>("/mapping/load_map",
      [this](const std::shared_ptr<my_nav2_interfaces::srv::MapFile::Request> request,
      std::shared_ptr<my_nav2_interfaces::srv::MapFile::Response> response) {
        try {
          if (request->path.empty()) {throw std::invalid_argument("Specify a snapshot directory or PCD file");}
          // 先完整验证再切换；失败加载不会清掉当前地图。成功后停止融合，防止不同 odom 原点混图。
          auto next = loadMap(request->path, frame_, max_points_);
          {
            std::lock_guard<std::mutex> lock(state_mutex_);
            data_ = std::move(next);
            loaded_ = true;
            input_.reset();
            cache_dirty_ = true;
            response->success = true;
            response->message = "Loaded map; viewing only. Restart a new session to build again.";
            response->points = data_.cloud->size();
            response->keyframes = data_.keyframes.size();
          }
          publishMap();
        } catch (const std::exception & ex) {response->message = ex.what();}
      }, rmw_qos_profile_services_default, io_group_);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
      std::bind(&CloudMapper::publishMap, this));
  }

private:
  void onKeyframe(const my_nav2_interfaces::msg::MappingKeyframe::SharedPtr msg)
  {
    bool loop_triggered = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (loaded_ || paused_) {return;}
      const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
      const auto & history = session_->keyframes();
      if (msg->id < history.size() && history[msg->id].stamp_ns == stamp) {return;}
      if (msg->id != history.size()) {
        paused_ = true;
        RCLCPP_ERROR(get_logger(),
          "Keyframe sequence broke: expected %zu, received %lu. Mapping paused; restart both nodes together.",
          history.size(), msg->id);
        return;
      }
      try {
        if (msg->header.frame_id != frame_ || msg->cloud.header.frame_id.empty() ||
          msg->cloud.header.stamp != msg->header.stamp || msg->cloud.width == 0 ||
          msg->cloud.height == 0 ||
          static_cast<uint64_t>(msg->cloud.width) * msg->cloud.height > max_points_ ||
          static_cast<uint64_t>(msg->cloud.row_step) * msg->cloud.height != msg->cloud.data.size() ||
          static_cast<uint64_t>(msg->cloud.width) * msg->cloud.point_step > msg->cloud.row_step)
        {throw std::invalid_argument("Keyframe cloud frame, timestamp or layout is invalid");}
        for (const std::string field : {"x", "y", "z"}) {
          bool found = false;
          for (const auto & candidate : msg->cloud.fields) {
            found |= candidate.name == field && candidate.count == 1 &&
              candidate.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
              static_cast<uint64_t>(candidate.offset) + sizeof(float) <= msg->cloud.point_step;
          }
          if (!found) {throw std::invalid_argument("Keyframe cloud must have float32 x/y/z fields");}
        }
        const auto & q = msg->pose.orientation;
        Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
        if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1) > 0.01) {
          throw std::invalid_argument("Keyframe quaternion is invalid");
        }
        Keyframe keyframe;
        keyframe.id = msg->id;
        keyframe.stamp_ns = stamp;
        keyframe.sensor_frame = msg->cloud.header.frame_id;
        tf2::fromMsg(msg->pose, keyframe.pose);
        auto cloud = std::make_shared<Cloud>();
        pcl::fromROSMsg(msg->cloud, *cloud);
        keyframe.cloud = cloud;
        session_->add(keyframe);
        cache_dirty_ = true;
        if (const auto ev = session_->consumeLastLoopEvent()) {
          loop_triggered = true;
          RCLCPP_INFO(
            get_logger(),
            "[LOOP CLOSURE #%zu] KF %zu -> KF %zu | sc=%.3f inliers=%.1f%% rmse=%.3fm | "
            "PGO iters=%d converged=%s max_corr=%.3fm | rebuilt voxels=%zu",
            ev->loop_count, ev->to_id, ev->from_id, ev->sc_distance,
            ev->inlier_ratio * 100.0, ev->fitness_rmse,
            ev->pgo_iterations, ev->pgo_converged ? "true" : "false",
            ev->max_pose_correction_m, ev->rebuilt_voxels);
        } else {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "3D map: %zu archived keyframes, %zu voxels", session_->keyframes().size(), session_->pointCount());
        }
      } catch (const std::invalid_argument & ex) {
        RCLCPP_ERROR(get_logger(), "Keyframe %lu rejected: %s", msg->id, ex.what());
      } catch (const std::runtime_error & ex) {
        paused_ = true;
        RCLCPP_ERROR(get_logger(), "3D mapping paused at keyframe %lu: %s", msg->id, ex.what());
      } catch (const std::exception & ex) {
        paused_ = true;
        RCLCPP_ERROR(get_logger(), "3D mapping paused at keyframe %lu: %s", msg->id, ex.what());
      }
    }
    if (loop_triggered) {
      publishMap();
    }
  }

  void publishLoopMarkers(const rclcpp::Time & stamp)
  {
    if (!session_ || session_->loopClosures().empty()) {return;}
    const auto & kfs = session_->keyframes();
    const auto & loops = session_->loopClosures();

    visualization_msgs::msg::MarkerArray arr;
    visualization_msgs::msg::Marker lines;
    lines.header.frame_id = frame_;
    lines.header.stamp = stamp;
    lines.ns = "loop_edges";
    lines.id = 0;
    lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    lines.action = visualization_msgs::msg::Marker::ADD;
    lines.scale.x = 0.20;
    lines.color.r = 1.0f;
    lines.color.g = 0.85f;
    lines.color.b = 0.15f;
    lines.color.a = 0.95f;

    visualization_msgs::msg::Marker nodes;
    nodes.header = lines.header;
    nodes.ns = "loop_nodes";
    nodes.id = 1;
    nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    nodes.action = visualization_msgs::msg::Marker::ADD;
    nodes.scale.x = 0.55;
    nodes.scale.y = 0.55;
    nodes.scale.z = 0.55;
    nodes.color.r = 0.05f;
    nodes.color.g = 0.95f;
    nodes.color.b = 0.95f;
    nodes.color.a = 0.95f;

    for (const auto & lc : loops) {
      if (lc.from_id >= kfs.size() || lc.to_id >= kfs.size()) {continue;}
      const auto & pa = kfs[lc.from_id].pose.translation();
      const auto & pb = kfs[lc.to_id].pose.translation();
      geometry_msgs::msg::Point ga, gb;
      ga.x = pa.x(); ga.y = pa.y(); ga.z = pa.z() + 0.5;
      gb.x = pb.x(); gb.y = pb.y(); gb.z = pb.z() + 0.5;
      lines.points.push_back(ga);
      lines.points.push_back(gb);
      nodes.points.push_back(ga);
      nodes.points.push_back(gb);
    }
    arr.markers.push_back(std::move(lines));
    arr.markers.push_back(std::move(nodes));
    loop_marker_pub_->publish(arr);
  }

  void publishMap()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!loaded_ && session_->pointCount() == 0) {return;}
    if (cache_dirty_) {
      if (!loaded_) {data_ = session_->data();}
      pcl::toROSMsg(*data_.cloud, map_message_);
      map_message_.header.frame_id = data_.frame;
      path_message_.poses.clear();
      for (const auto & frame : data_.keyframes) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = data_.frame;
        pose.header.stamp = rclcpp::Time(frame.stamp_ns, RCL_ROS_TIME);
        pose.pose = tf2::toMsg(frame.pose);
        path_message_.poses.push_back(pose);
      }
      cache_dirty_ = false;
    }
    const rclcpp::Time stamp = now();
    map_message_.header.stamp = stamp;
    path_message_.header = map_message_.header;
    map_pub_->publish(map_message_);
    path_pub_->publish(path_message_);
    publishLoopMarkers(stamp);
  }

  std::string frame_;
  size_t max_points_;
  bool loaded_{false}, paused_{false}, cache_dirty_{true};
  std::unique_ptr<MappingSession> session_;
  MapData data_;
  std::mutex state_mutex_;
  rclcpp::CallbackGroup::SharedPtr io_group_;
  sensor_msgs::msg::PointCloud2 map_message_;
  nav_msgs::msg::Path path_message_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr loop_marker_pub_;
  rclcpp::Subscription<my_nav2_interfaces::msg::MappingKeyframe>::SharedPtr input_;
  rclcpp::Service<my_nav2_interfaces::srv::MapFile>::SharedPtr save_, load_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace my_nav2_mapping

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<my_nav2_mapping::CloudMapper>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("cloud_mapper"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
