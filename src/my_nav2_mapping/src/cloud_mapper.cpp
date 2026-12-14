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
    if (limit < 1 || !std::isfinite(rate) || rate <= 0 || frame_.empty() || min_voxel_points < 1) {
      throw std::invalid_argument("Invalid mapper capacity, publishing rate, min_voxel_points or frame");
    }
    max_points_ = static_cast<size_t>(limit);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/mapping/map", rclcpp::QoS(1).transient_local());
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/mapping/trajectory", rclcpp::QoS(1).transient_local());
    if (load.empty()) {
      session_ = std::make_unique<MappingSession>(
        frame_, leaf, max_points_, archive, remove_dynamic,
        static_cast<uint64_t>(min_voxel_points));
      input_ = create_subscription<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/mapping_keyframe", rclcpp::QoS(200).transient_local(),
        std::bind(&CloudMapper::onKeyframe, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "3D mapping in %s; keyframes archived at %s",
        frame_.c_str(), session_->directory().c_str());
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
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "3D map: %zu archived keyframes, %zu voxels", session_->keyframes().size(), session_->pointCount());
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
    map_message_.header.stamp = now();
    path_message_.header = map_message_.header;
    map_pub_->publish(map_message_);
    path_pub_->publish(path_message_);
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
