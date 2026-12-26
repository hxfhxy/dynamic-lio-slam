#include "my_nav2_mapping/map_localizer.hpp"
#include "global_pose_publisher.hpp"
#include "keyframe_queue.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <pcl/io/pcd_io.h>
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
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
    frame_ = declare_parameter<std::string>("map_frame", "map");
    // Keep legacy single-frame configurations working if they supplied only a custom frame.
    odom_frame_ = declare_parameter<std::string>("odom_frame", frame_ == "map" ? "odom" : frame_);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    localize_on_load_ = declare_parameter("localize_on_load", frame_ != odom_frame_);
    if (localize_on_load_ && frame_ == odom_frame_) {
      throw std::invalid_argument("Localization requires separate map and odom frames");
    }
    const double leaf = declare_parameter("map_voxel_leaf", 0.1);
    const int64_t limit = declare_parameter("max_voxels", 2000000);
    const double rate = declare_parameter("publish_rate", 1.0);
    const auto archive = declare_parameter<std::string>("archive_directory", "");
    const auto load = declare_parameter<std::string>("load_path", "");
    remove_dynamic_ = declare_parameter("remove_dynamic_voxels", true);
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
    loop_cfg.max_yaw_diff_rad = declare_parameter("loop_max_yaw_diff_rad", loop_cfg.max_yaw_diff_rad);
    loop_cfg.enable_submap_revisit =
      declare_parameter("loop_enable_submap_revisit", loop_cfg.enable_submap_revisit);
    loop_cfg.submap_spatial_radius =
      declare_parameter("loop_submap_spatial_radius", loop_cfg.submap_spatial_radius);
    loop_cfg.submap_attempt_stride = static_cast<size_t>(std::max<int64_t>(
      1, declare_parameter("loop_submap_attempt_stride",
      static_cast<int64_t>(loop_cfg.submap_attempt_stride))));
    loop_cfg.degeneracy_ratio_thresh =
      declare_parameter("loop_degeneracy_ratio_thresh", loop_cfg.degeneracy_ratio_thresh);
    if (!std::isfinite(loop_cfg.max_yaw_diff_rad) || loop_cfg.max_yaw_diff_rad <= 0.0 ||
      !std::isfinite(loop_cfg.submap_spatial_radius) || loop_cfg.submap_spatial_radius <= 0.0 ||
      !std::isfinite(loop_cfg.degeneracy_ratio_thresh) || loop_cfg.degeneracy_ratio_thresh < 0.0 ||
      loop_cfg.degeneracy_ratio_thresh > 1.0)
    {
      throw std::invalid_argument("Invalid loop closure yaw, submap or degeneracy thresholds");
    }
    if (enable_loop_closure && loop_cfg.enable_submap_revisit &&
      loop_cfg.degeneracy_ratio_thresh == 0.0)
    {
      RCLCPP_INFO(
        get_logger(),
        "loop_degeneracy_ratio_thresh=0 disables degeneracy attenuation; "
        "submap revisit loops will use isotropic weights and require full 6-DOF convergence");
    }

    PoseGraphOptions pgo_opts;
    pgo_opts.max_iterations = static_cast<int>(declare_parameter("pgo_max_iterations", 25));
    pgo_opts.huber_delta = declare_parameter("loop_huber_delta", 2.0);
    pgo_opts.initial_lambda = declare_parameter("pgo_initial_lambda", pgo_opts.initial_lambda);
    pgo_opts.loop_translation_scale = declare_parameter("pgo_loop_translation_scale", 1.0);
    pgo_opts.loop_yaw_scale = declare_parameter("pgo_loop_yaw_scale", 1.0);

    if (limit < 1 || !std::isfinite(rate) || rate <= 0 || frame_.empty() || min_voxel_points < 1) {
      throw std::invalid_argument("Invalid mapper capacity, publishing rate, min_voxel_points or frame");
    }
    max_points_ = static_cast<size_t>(limit);
    min_points_ = static_cast<uint64_t>(min_voxel_points);
    loc_config_.registration = loop_cfg;
    loc_config_.registration.submap_half_window = declare_parameter("localization_half_window", 2);
    loc_config_.registration.min_inlier_ratio = declare_parameter("localization_min_overlap", 0.72);
    loc_config_.registration.max_fitness_rmse = declare_parameter(
      "localization_max_rmse", loop_cfg.max_fitness_rmse);
    loc_config_.registration.sc_global_max_distance = declare_parameter("localization_sc_distance", 0.22);
    loc_config_.candidates = declare_parameter("localization_candidates", 3);
    loc_config_.confirmations = declare_parameter("localization_confirmations", 2);
    loc_config_.max_misses = declare_parameter("localization_max_misses", 3);
    loc_config_.max_update_m = declare_parameter("localization_max_update_m", 0.8);
    loc_config_.max_update_rad = declare_parameter("localization_max_update_rad", 0.2);
    const double timeout = declare_parameter("localization_timeout_sec", 2.0);
    if (!(timeout > 0 && timeout <= 3600)) {throw std::invalid_argument("Invalid fix timeout");}
    timeout_ns_ = static_cast<int64_t>(timeout * 1e9);
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/localization/status", rclcpp::QoS(1).transient_local());
    if (frame_ != odom_frame_ && (load.empty() || localize_on_load_)) {
      global_pose_ = std::make_unique<GlobalPosePublisher>(*this, frame_, odom_frame_, base_frame_);
    }
    if (localize_on_load_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
      initial_pose_sub_ = create_subscription<InitialPose>("/initialpose", 1,
        std::bind(&CloudMapper::onInitialPose, this, std::placeholders::_1));
      watchdog_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (localizer_ && global_pose_->expired()) {
            global_pose_->set(std::nullopt);
            localizer_->reset();
            status("lost");
          }
        });
    }
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/mapping/map", rclcpp::QoS(1).transient_local());
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/mapping/trajectory", rclcpp::QoS(1).transient_local());
    loop_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/mapping/loop_edges", rclcpp::QoS(1).transient_local());
    if (load.empty()) {
      session_ = std::make_unique<MappingSession>(
        frame_, leaf, max_points_, archive, remove_dynamic_,
        static_cast<uint64_t>(min_voxel_points), enable_loop_closure, loop_cfg, pgo_opts, true);
      queue_ = std::make_shared<KeyframeQueue>(
        [this](const Observation::SharedPtr & msg) {onKeyframe(msg);});
      input_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions options;
      options.callback_group = input_group_;
      input_ = create_subscription<my_nav2_interfaces::msg::MappingKeyframe>(
        "/frontend/mapping_keyframe", rclcpp::QoS(200).transient_local(),
        [queue = queue_](Observation::SharedPtr msg) {queue->push(std::move(msg));}, options);
      if (global_pose_) {global_pose_->set(session_->mapFromOdom());}
      status("mapping");
      RCLCPP_INFO(get_logger(), "3D mapping in %s (loop_closure=%s); keyframes archived at %s",
        frame_.c_str(), enable_loop_closure ? "ON" : "OFF", session_->directory().c_str());
      if (enable_loop_closure) {
        RCLCPP_INFO(get_logger(),
          "PGO loop information scales: translation=%g yaw=%g | lambda=%g Huber=%g iterations=%d",
          pgo_opts.loop_translation_scale, pgo_opts.loop_yaw_scale, pgo_opts.initial_lambda,
          pgo_opts.huber_delta, pgo_opts.max_iterations);
      }
    } else {
      loadReference(load);
    }
    io_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    save_ = create_service<my_nav2_interfaces::srv::MapFile>("/mapping/save_map",
      [this](const std::shared_ptr<my_nav2_interfaces::srv::MapFile::Request> request,
      std::shared_ptr<my_nav2_interfaces::srv::MapFile::Response> response) {
        try {
          if (queue_) {queue_->flush();}
          auto snapshot = currentMap();
          std::filesystem::path destination(request->path);
          if (destination.empty()) {
            if (!session_) {throw std::invalid_argument("Specify a new snapshot directory");}
            destination = session_->directory() / "snapshots" /
              ("map_" + std::to_string(snapshot.keyframes.size()));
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
          loadReference(request->path);
          response->success = true;
          response->message = localize_on_load_ ?
            "Reference loaded. Check /localization/status for a verified fix." : "Loaded for viewing.";
          response->points = data_.cloud->size();
          response->keyframes = data_.keyframes.size();
          publishMap();
        } catch (const std::exception & ex) {response->message = ex.what();}
      }, rmw_qos_profile_services_default, io_group_);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate),
      std::bind(&CloudMapper::publishMap, this));
  }

  ~CloudMapper() override
  {
    input_.reset();
    supplemental_.reset();
    if (queue_) {queue_->close();}
  }

  void finish()
  {
    if (!queue_ || !session_) {return;}
    queue_->close();
    const auto root = session_->directory();
    const auto & history = session_->keyframes();
    std::cout << "[Mapping drain] received=" << queue_->received()
              << " archived=" << history.size() << " pending=" << queue_->backlog()
              << " peak=" << queue_->peak() << " paused=" << paused_ << std::endl;
    // Write the final lidar trajectory atomically before the more expensive
    // projection. The evaluator may already have shut down its DDS context.
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(root / ".trajectory.tmp");
    out << std::setprecision(17);
    for (const auto & f : history) {
      const Eigen::Quaterniond q(f.pose.rotation());
      out << f.stamp_ns << ' ' << f.pose.translation().transpose() << ' '
          << q.coeffs().transpose() << '\n';
    }
    out.close();
    std::filesystem::rename(root / ".trajectory.tmp", root / "trajectory_lidar_ns.txt");
    if (history.empty()) {return;}
    const auto final = currentMap();
    if (!final.cloud || final.cloud->empty() ||
      pcl::io::savePCDFileBinaryCompressed((root / ".map.tmp.pcd").string(), *final.cloud) != 0)
    {throw std::runtime_error("Cannot finalize archive map.pcd");}
    std::filesystem::rename(root / ".map.tmp.pcd", root / "map.pcd");
    std::cout << "[Mapping final] keyframes=" << history.size() << " points="
              << final.cloud->size() << " path=" << (root / "map.pcd") << std::endl;
  }

private:
  using InitialPose = geometry_msgs::msg::PoseWithCovarianceStamped;
  using Observation = my_nav2_interfaces::msg::MappingKeyframe;

  void status(const std::string & value)
  {
    if (status_ == value) {return;}
    status_ = value;
    std_msgs::msg::String msg;
    msg.data = value;
    status_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Localization status: %s", value.c_str());
  }

  void loadReference(std::filesystem::path path)
  {
    if (path.empty()) {throw std::invalid_argument("Specify an archive, snapshot or PCD");}
    if (localize_on_load_ && std::filesystem::is_regular_file(path) && path.filename() == "map.pcd" &&
      std::filesystem::exists(path.parent_path() / "metadata.yaml"))
    {path = std::filesystem::absolute(path).parent_path();}
    // Build and validate the entire new index before stopping a running session.
    auto next = loadMap(path, frame_, max_points_, min_points_, remove_dynamic_);
    std::unique_ptr<MapLocalizer> localizer;
    if (localize_on_load_) {
      localizer = std::make_unique<MapLocalizer>(next, loc_config_);
      // Old archives called their global coordinates "odom". Keep those numbers,
      // but never identify that historical frame with the live odometry origin.
      next.frame = frame_;
    }
    input_.reset();
    supplemental_.reset();
    if (queue_) {
      queue_->close();
      queue_.reset();
    }
    std::lock_guard projection_lock(projection_mutex_);
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (global_pose_) {global_pose_->set(std::nullopt);}
    session_.reset();
    projection_ = MappingSession::Projection{};
    data_ = std::move(next);
    localizer_ = std::move(localizer);
    loaded_ = cache_dirty_ = true;
    paused_ = false;
    initial_base_.reset();
    path_message_.poses.clear();
    if (localizer_) {
      publishPath({}, frame_, now());
      // Do not consume transient historical samples when switching maps mid-run.
      input_ = create_subscription<Observation>("/frontend/mapping_keyframe", 2,
        std::bind(&CloudMapper::onKeyframe, this, std::placeholders::_1));
      supplemental_ = create_subscription<Observation>("/frontend/localization_scan", 1,
        std::bind(&CloudMapper::onKeyframe, this, std::placeholders::_1));
    }
    visualization_msgs::msg::MarkerArray clear;
    clear.markers.emplace_back().action = visualization_msgs::msg::Marker::DELETEALL;
    clear.markers.back().header.frame_id = data_.frame;
    loop_marker_pub_->publish(clear);
    status(localizer_ ? localizer_->status() : "viewing");
    RCLCPP_INFO(get_logger(), "Loaded read-only map: %zu points, %zu historical keyframes in %s",
      data_.cloud->size(), data_.keyframes.size(), data_.frame.c_str());
  }

  void onInitialPose(const InitialPose::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!localizer_) {return;}
    const auto & q = msg->pose.pose.orientation;
    Eigen::Isometry3d pose;
    tf2::fromMsg(msg->pose.pose, pose);
    if (msg->header.frame_id != frame_ || !pose.matrix().allFinite() ||
      std::abs(Eigen::Quaterniond(q.w, q.x, q.y, q.z).norm() - 1) > 0.01)
    {
      RCLCPP_WARN(get_logger(), "Invalid /initialpose; expected a base pose in %s", frame_.c_str());
      return;
    }
    initial_base_ = pose;
    global_pose_->set(std::nullopt);
    localizer_->reset();
    status("seeded");
  }

  void localize(const Keyframe & frame)
  {
    std::optional<Eigen::Isometry3d> seed;
    if (initial_base_) {
      try {
        seed = *initial_base_ * tf2::transformToEigen(tf_buffer_->lookupTransform(
            base_frame_, frame.sensor_frame, tf2::TimePointZero));
        initial_base_.reset();
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", e.what());
        return;
      }
    }
    const auto fix = localizer_->update(frame, seed);
    if (fix) {
      global_pose_->set(localizer_->mapFromOdom(), frame.stamp_ns, timeout_ns_);
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = frame_;
      pose.header.stamp = rclcpp::Time(frame.stamp_ns, RCL_ROS_TIME);
      pose.pose = tf2::toMsg(fix->map_sensor);
      path_message_.poses.push_back(pose);
      path_message_.header = pose.header;
      path_pub_->publish(path_message_);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "Map match: lidar=[%.2f %.2f %.2f] overlap=%.1f%% rmse=%.3fm",
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
        100.0 * fix->overlap, fix->rmse);
    } else if (!localizer_->mapFromOdom()) {
      global_pose_->set(std::nullopt);
    }
    status(localizer_->status());
  }

  void onKeyframe(const my_nav2_interfaces::msg::MappingKeyframe::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if ((loaded_ && !localizer_) || paused_) {return;}
      if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000u) {
        RCLCPP_ERROR(get_logger(), "Keyframe %lu rejected: invalid timestamp", msg->id);
        return;
      }
      const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
      if (session_ && msg->id < session_->keyframes().size() &&
        session_->keyframes()[msg->id].stamp_ns == stamp) {return;}
      if (session_ && msg->id != session_->keyframes().size()) {
        paused_ = true;
        RCLCPP_ERROR(get_logger(),
          "Keyframe sequence broke: expected %zu, received %lu. Mapping paused; restart both nodes together.",
          session_->keyframes().size(), msg->id);
        return;
      }
      try {
        if (msg->header.frame_id != odom_frame_ || msg->cloud.header.frame_id.empty() ||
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
        if (localizer_) {
          localize(keyframe);
          return;
        }
        session_->add(keyframe);
        cache_dirty_ = true;
      } catch (const std::invalid_argument & ex) {
        RCLCPP_ERROR(get_logger(), "Keyframe %lu rejected: %s", msg->id, ex.what());
        return;
      } catch (const std::exception & ex) {
        paused_ = true;
        RCLCPP_ERROR(get_logger(), "3D mapping paused at keyframe %lu: %s", msg->id, ex.what());
        return;
      }
      if (!rclcpp::ok()) {return;}
      try {
        publishPath(session_->keyframes(), frame_, now());
        if (const auto ev = session_->consumeLastLoopEvent()) {
          if (global_pose_) {global_pose_->set(session_->mapFromOdom(), stamp);}
          publishLoopMarkers(now());
          RCLCPP_INFO(
            get_logger(),
            "[LOOP CLOSURE #%zu] KF %zu -> KF %zu | sc=%.3f inliers=%.1f%% rmse=%.3fm | "
            "PGO iters=%d converged=%s max_corr=%.3fm cost=%.6g->%.6g | pending=%zu",
            ev->loop_count, ev->to_id, ev->from_id, ev->sc_distance,
            ev->inlier_ratio * 100.0, ev->fitness_rmse,
            ev->pgo_iterations, ev->pgo_converged ? "true" : "false",
            ev->max_pose_correction_m, ev->initial_cost, ev->final_cost, queue_->backlog() - 1);
        } else {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "3D map: %zu archived keyframes, pending=%zu", session_->keyframes().size(),
            queue_->backlog() - 1);
        }
      } catch (const std::exception & ex) {
        // A DDS shutdown racing publish() must never pause the archive worker.
        if (rclcpp::ok()) {RCLCPP_ERROR(get_logger(), "Path publication failed: %s", ex.what());}
      }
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

  void publishPath(const std::vector<ArchivedKeyframe> & frames,
    const std::string & frame_id, const rclcpp::Time & stamp)
  {
    path_message_.poses.clear();
    path_message_.header.frame_id = frame_id;
    path_message_.header.stamp = stamp;
    for (const auto & frame : frames) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = frame_id;
      pose.header.stamp = rclcpp::Time(frame.stamp_ns, RCL_ROS_TIME);
      pose.pose = tf2::toMsg(frame.pose);
      path_message_.poses.push_back(pose);
    }
    path_pub_->publish(path_message_);
  }

  MapData currentMap()
  {
    // Projection and saving share one incremental grid. Only copy the pose
    // history while holding the ingestion lock; cloud.pcd is immutable.
    std::lock_guard projection_lock(projection_mutex_);
    MapData result;
    {
      std::lock_guard lock(state_mutex_);
      if (loaded_ || (data_.cloud && data_.keyframes.size() == session_->keyframes().size() &&
        data_.revision == session_->loopClosures().size()))
      {
        return data_;
      }
      result = session_->history();
    }
    result.cloud = projection_.render(result, max_points_);
    {
      std::lock_guard lock(state_mutex_);
      data_ = result;
    }
    return result;
  }

  void publishMap()
  {
    {
      std::lock_guard lock(state_mutex_);
      if (!cache_dirty_ || (session_ && session_->keyframes().empty())) {return;}
    }
    try {
      const auto result = currentMap();
      sensor_msgs::msg::PointCloud2 message;
      pcl::toROSMsg(*result.cloud, message);
      message.header.frame_id = result.frame;
      message.header.stamp = now();
      std::lock_guard lock(state_mutex_);
      // A load or a new PGO revision may have superseded this projection.
      if (!rclcpp::ok() || result.cloud != data_.cloud ||
        (session_ && session_->loopClosures().size() != result.revision)) {return;}
      map_pub_->publish(message);
      if (loaded_ && !localizer_) {publishPath(result.keyframes, result.frame, now());}
      cache_dirty_ = session_ && session_->keyframes().size() != result.keyframes.size();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Map projection failed: %s", e.what());
    }
  }

  std::string frame_, odom_frame_, base_frame_, status_;
  bool localize_on_load_{false}, remove_dynamic_{false};
  uint64_t min_points_{1};
  LocalizationConfig loc_config_;
  std::unique_ptr<MapLocalizer> localizer_;
  std::unique_ptr<GlobalPosePublisher> global_pose_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<Eigen::Isometry3d> initial_base_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<InitialPose>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<Observation>::SharedPtr supplemental_;
  size_t max_points_;
  bool loaded_{false}, paused_{false}, cache_dirty_{true};
  std::unique_ptr<MappingSession> session_;
  MapData data_;
  std::mutex state_mutex_;
  rclcpp::CallbackGroup::SharedPtr io_group_;
  rclcpp::CallbackGroup::SharedPtr input_group_;
  std::mutex projection_mutex_;
  MappingSession::Projection projection_;
  nav_msgs::msg::Path path_message_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr loop_marker_pub_;
  rclcpp::Subscription<my_nav2_interfaces::msg::MappingKeyframe>::SharedPtr input_;
  rclcpp::Service<my_nav2_interfaces::srv::MapFile>::SharedPtr save_, load_;
  int64_t timeout_ns_;
  rclcpp::TimerBase::SharedPtr timer_, watchdog_;
  // Destroy first, so a worker cannot outlive the state it accesses.
  std::shared_ptr<KeyframeQueue> queue_;
};
}  // namespace my_nav2_mapping

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<my_nav2_mapping::CloudMapper>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    node->finish();
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(rclcpp::get_logger("cloud_mapper"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
