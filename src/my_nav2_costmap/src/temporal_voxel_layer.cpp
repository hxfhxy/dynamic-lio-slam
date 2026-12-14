#include "my_nav2_costmap/temporal_voxel_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace my_nav2_costmap
{

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
}  // namespace

void TemporalVoxelLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TemporalVoxelLayer failed to lock lifecycle node");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/points")));
  declareParameter("publish_marked_cloud", rclcpp::ParameterValue(false));
  declareParameter("z_resolution", rclcpp::ParameterValue(0.10));
  declareParameter("min_obstacle_height", rclcpp::ParameterValue(0.25));
  declareParameter("max_obstacle_height", rclcpp::ParameterValue(1.50));
  declareParameter("obstacle_min_range", rclcpp::ParameterValue(0.10));
  declareParameter("obstacle_max_range", rclcpp::ParameterValue(3.0));
  declareParameter("clear_max_range", rclcpp::ParameterValue(3.5));
  declareParameter("min_elevation_deg", rclcpp::ParameterValue(-15.0));
  declareParameter("max_elevation_deg", rclcpp::ParameterValue(15.0));
  declareParameter("num_azimuth_bins", rclcpp::ParameterValue(360));
  declareParameter("num_elevation_bins", rclcpp::ParameterValue(16));
  declareParameter("az_neighbor_radius", rclcpp::ParameterValue(1));
  declareParameter("visibility_margin", rclcpp::ParameterValue(0.20));
  declareParameter("free_decay_time", rclcpp::ParameterValue(0.25));
  declareParameter("free_clear_hits", rclcpp::ParameterValue(2));
  declareParameter("occluded_decay_time", rclcpp::ParameterValue(0.0));
  declareParameter("filter_self_box", rclcpp::ParameterValue(true));
  declareParameter("transform_tolerance", rclcpp::ParameterValue(0.5));
  declareParameter("dynamic_clusters_topic", rclcpp::ParameterValue(std::string("")));
  declareParameter("prediction_horizon", rclcpp::ParameterValue(0.0));
  declareParameter("prediction_step", rclcpp::ParameterValue(0.20));
  declareParameter("min_prediction_speed", rclcpp::ParameterValue(0.14));
  declareParameter("max_prediction_dist", rclcpp::ParameterValue(0.45));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".topic", topic_);
  node->get_parameter(name_ + ".publish_marked_cloud", publish_marked_cloud_);
  node->get_parameter(name_ + ".transform_tolerance", transform_tolerance_);
  node->get_parameter(name_ + ".dynamic_clusters_topic", dynamic_clusters_topic_);
  node->get_parameter(name_ + ".prediction_horizon", prediction_horizon_);
  node->get_parameter(name_ + ".prediction_step", prediction_step_);
  node->get_parameter(name_ + ".min_prediction_speed", min_prediction_speed_);
  node->get_parameter(name_ + ".max_prediction_dist", max_prediction_dist_);

  TemporalVoxelGrid::Config cfg;
  cfg.xy_resolution = layered_costmap_->getCostmap()->getResolution();
  node->get_parameter(name_ + ".z_resolution", cfg.z_resolution);
  node->get_parameter(name_ + ".min_obstacle_height", cfg.min_obstacle_height);
  node->get_parameter(name_ + ".max_obstacle_height", cfg.max_obstacle_height);
  node->get_parameter(name_ + ".obstacle_min_range", cfg.obstacle_min_range);
  node->get_parameter(name_ + ".obstacle_max_range", cfg.obstacle_max_range);
  node->get_parameter(name_ + ".clear_max_range", cfg.clear_max_range);
  double min_el_deg = -15.0;
  double max_el_deg = 15.0;
  node->get_parameter(name_ + ".min_elevation_deg", min_el_deg);
  node->get_parameter(name_ + ".max_elevation_deg", max_el_deg);
  cfg.min_elevation_rad = min_el_deg * kDegToRad;
  cfg.max_elevation_rad = max_el_deg * kDegToRad;
  node->get_parameter(name_ + ".num_azimuth_bins", cfg.num_az_bins);
  node->get_parameter(name_ + ".num_elevation_bins", cfg.num_el_bins);
  node->get_parameter(name_ + ".az_neighbor_radius", cfg.az_neighbor_radius);
  node->get_parameter(name_ + ".visibility_margin", cfg.visibility_margin);
  node->get_parameter(name_ + ".free_decay_time", cfg.free_decay_time);
  node->get_parameter(name_ + ".free_clear_hits", cfg.free_clear_hits);
  node->get_parameter(name_ + ".occluded_decay_time", cfg.occluded_decay_time);
  node->get_parameter(name_ + ".filter_self_box", cfg.filter_self_box);

  grid_ = std::make_unique<TemporalVoxelGrid>(cfg);
  global_frame_ = layered_costmap_->getGlobalFrameID();
  rolling_window_ = layered_costmap_->isRolling();

  if (node->has_parameter("robot_base_frame")) {
    node->get_parameter("robot_base_frame", robot_base_frame_);
  }
  if (robot_base_frame_.empty()) {
    robot_base_frame_ = "base_footprint";
  }

  default_value_ = nav2_costmap_2d::NO_INFORMATION;
  matchSize();

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = callback_group_;
  cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    topic_, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&TemporalVoxelLayer::onCloud, this, std::placeholders::_1),
    sub_options);

  if (!dynamic_clusters_topic_.empty() && prediction_horizon_ > 1e-3) {
    clusters_sub_ = node->create_subscription<geometry_msgs::msg::PoseArray>(
      dynamic_clusters_topic_, rclcpp::QoS(5).reliable(),
      std::bind(&TemporalVoxelLayer::onDynamicClusters, this, std::placeholders::_1),
      sub_options);
  }

  if (publish_marked_cloud_) {
    marked_cloud_pub_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "voxel_marked_cloud", rclcpp::QoS(1));
  }

  current_ = true;
  RCLCPP_INFO(
    logger_,
    "Initialized TemporalVoxelLayer '%s' on %s (obs_range=%.1fm, clear_range=%.1fm, "
    "free_decay=%.2fs/%d hits, occluded_decay=%.2fs)",
    name_.c_str(), topic_.c_str(), cfg.obstacle_max_range, cfg.clear_max_range,
    cfg.free_decay_time, cfg.free_clear_hits, cfg.occluded_decay_time);
}

void TemporalVoxelLayer::activate()
{
  if (marked_cloud_pub_) {
    marked_cloud_pub_->on_activate();
  }
}

void TemporalVoxelLayer::deactivate()
{
  if (marked_cloud_pub_) {
    marked_cloud_pub_->on_deactivate();
  }
}

void TemporalVoxelLayer::reset()
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  if (grid_) {
    grid_->clear();
  }
  pending_cloud_.reset();
  has_pending_cloud_ = false;
  latest_clusters_.reset();
  predicted_discs_.clear();
  last_pred_bounds_ = DirtyBounds{};
  last_scan_stamp_s_ = -1.0;

  const auto * master = layered_costmap_->getCostmap();
  addExtraBounds(
    master->getOriginX(), master->getOriginY(),
    master->getOriginX() + master->getSizeInMetersX(),
    master->getOriginY() + master->getSizeInMetersY());
  current_ = true;
}

void TemporalVoxelLayer::clearArea(int start_x, int start_y, int end_x, int end_y, bool invert)
{
  if (!grid_) {
    return;
  }
  const auto * master = layered_costmap_->getCostmap();
  double wx0 = 0.0, wy0 = 0.0, wx1 = 0.0, wy1 = 0.0;
  master->mapToWorld(static_cast<unsigned int>(std::max(0, start_x)),
    static_cast<unsigned int>(std::max(0, start_y)), wx0, wy0);
  master->mapToWorld(static_cast<unsigned int>(std::max(0, end_x)),
    static_cast<unsigned int>(std::max(0, end_y)), wx1, wy1);
  const double min_x = std::min(wx0, wx1);
  const double max_x = std::max(wx0, wx1);
  const double min_y = std::min(wy0, wy1);
  const double max_y = std::max(wy0, wy1);

  const auto dirty = grid_->clearBox(min_x, min_y, max_x, max_y, invert);
  if (dirty.dirty) {
    addExtraBounds(dirty.min_x, dirty.min_y, dirty.max_x, dirty.max_y);
  }
}

void TemporalVoxelLayer::onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  pending_cloud_ = msg;
  has_pending_cloud_ = true;
}

void TemporalVoxelLayer::onDynamicClusters(const geometry_msgs::msg::PoseArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_clusters_ = msg;
}

void TemporalVoxelLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_ || !grid_) {
    return;
  }

  useExtraBounds(min_x, min_y, max_x, max_y);

  sensor_msgs::msg::PointCloud2::SharedPtr cloud;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (has_pending_cloud_) {
      cloud = pending_cloud_;
      has_pending_cloud_ = false;
    }
  }

  if (cloud && !cloud->header.frame_id.empty()) {
    const rclcpp::Time stamp(cloud->header.stamp);
    const double stamp_s = stamp.seconds();
    if (last_scan_stamp_s_ > 0.0 && stamp_s + 1.0 < last_scan_stamp_s_) {
      // 仿真时钟回退重启
      grid_->clear();
    }
    last_scan_stamp_s_ = stamp_s;

    Eigen::Isometry3d world_from_sensor = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d base_from_sensor = Eigen::Isometry3d::Identity();
    bool have_base_tf = false;
    try {
      geometry_msgs::msg::TransformStamped tf_ws;
      if (tf_->canTransform(
          global_frame_, cloud->header.frame_id, stamp,
          tf2::durationFromSec(std::min(0.05, transform_tolerance_))))
      {
        tf_ws = tf_->lookupTransform(global_frame_, cloud->header.frame_id, stamp);
      } else {
        tf_ws = tf_->lookupTransform(global_frame_, cloud->header.frame_id, tf2::TimePointZero);
      }
      world_from_sensor = tf2::transformToEigen(tf_ws);

      if (grid_->config().filter_self_box) {
        const auto tf_bs = tf_->lookupTransform(
          robot_base_frame_, cloud->header.frame_id, tf2::TimePointZero);
        base_from_sensor = tf2::transformToEigen(tf_bs);
        have_base_tf = true;
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "TemporalVoxelLayer '%s' TF lookup (%s <- %s) failed: %s",
        name_.c_str(), global_frame_.c_str(), cloud->header.frame_id.c_str(), ex.what());
      return;
    }

    const size_t total_points =
      static_cast<size_t>(cloud->width) * static_cast<size_t>(cloud->height);
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(total_points);
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*cloud, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        pts.emplace_back(static_cast<double>(x), static_cast<double>(y), static_cast<double>(z));
      }
    }

    const auto dirty = grid_->integrateScan(
      stamp_s, world_from_sensor, pts, have_base_tf ? &base_from_sensor : nullptr);
    if (dirty.dirty) {
      *min_x = std::min(*min_x, dirty.min_x);
      *min_y = std::min(*min_y, dirty.min_y);
      *max_x = std::max(*max_x, dirty.max_x);
      *max_y = std::max(*max_y, dirty.max_y);
    }

    if (publish_marked_cloud_) {
      publishMarkedCloud(stamp);
    }
  }

  if (rolling_window_) {
    const auto * master = layered_costmap_->getCostmap();
    const double half_x = 0.5 * master->getSizeInMetersX();
    const double half_y = 0.5 * master->getSizeInMetersY();
    const auto pruned = grid_->pruneOutside(
      robot_x - half_x, robot_y - half_y, robot_x + half_x, robot_y + half_y);
    if (pruned.dirty) {
      *min_x = std::min(*min_x, pruned.min_x);
      *min_y = std::min(*min_y, pruned.min_y);
      *max_x = std::max(*max_x, pruned.max_x);
      *max_y = std::max(*max_y, pruned.max_y);
    }
  }

  // 若启用恒速动态预测，则把正在移动的行人前向投影 0.2~prediction_horizon s 写入瞬时预测盘（无残影、仅前向预警）
  if (last_pred_bounds_.dirty) {
    *min_x = std::min(*min_x, last_pred_bounds_.min_x);
    *min_y = std::min(*min_y, last_pred_bounds_.min_y);
    *max_x = std::max(*max_x, last_pred_bounds_.max_x);
    *max_y = std::max(*max_y, last_pred_bounds_.max_y);
  }
  predicted_discs_.clear();
  DirtyBounds cur_pred_bounds;
  if (!dynamic_clusters_topic_.empty() && prediction_horizon_ > 1e-3) {
    geometry_msgs::msg::PoseArray::SharedPtr clusters;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      clusters = latest_clusters_;
    }
    const double now_s = (last_scan_stamp_s_ > 0.0) ? last_scan_stamp_s_ : clock_->now().seconds();
    if (clusters && !clusters->poses.empty() &&
      std::abs(now_s - rclcpp::Time(clusters->header.stamp).seconds()) <= 0.40)
    {
      Eigen::Isometry3d world_from_clusters = Eigen::Isometry3d::Identity();
      bool tf_ok = true;
      if (!clusters->header.frame_id.empty() && clusters->header.frame_id != global_frame_) {
        try {
          const auto tf_wc = tf_->lookupTransform(
            global_frame_, clusters->header.frame_id, tf2::TimePointZero);
          world_from_clusters = tf2::transformToEigen(tf_wc);
        } catch (const tf2::TransformException &) {
          tf_ok = false;
        }
      }
      if (tf_ok) {
        const Eigen::Matrix2d rot2 = world_from_clusters.linear().topLeftCorner<2, 2>();
        const double step = std::max(0.08, prediction_step_);
        const double max_range = grid_->config().obstacle_max_range;
        for (const auto & p : clusters->poses) {
          const Eigen::Vector3d pos_w = world_from_clusters * Eigen::Vector3d(p.position.x, p.position.y, 0.0);
          if (std::hypot(pos_w.x() - robot_x, pos_w.y() - robot_y) > max_range) {
            continue;
          }
          const Eigen::Vector2d vel_w = rot2 * Eigen::Vector2d(p.orientation.x, p.orientation.y);
          const double speed = vel_w.norm();
          if (speed < min_prediction_speed_) {
            continue;
          }
          const double radius = std::clamp(p.position.z, 0.14, 0.28);
          for (double t = step; t <= prediction_horizon_ + 1e-6; t += step) {
            const double travel = std::min(speed * t, max_prediction_dist_);
            const Eigen::Vector2d pred = pos_w.head<2>() + (vel_w / speed) * travel;
            predicted_discs_.push_back(PredictedDisc{pred.x(), pred.y(), radius});
            cur_pred_bounds.touch(pred.x(), pred.y(), radius + grid_->config().xy_resolution);
          }
        }
      }
    }
  }
  if (cur_pred_bounds.dirty) {
    *min_x = std::min(*min_x, cur_pred_bounds.min_x);
    *min_y = std::min(*min_y, cur_pred_bounds.min_y);
    *max_x = std::max(*max_x, cur_pred_bounds.max_x);
    *max_y = std::max(*max_y, cur_pred_bounds.max_y);
  }
  last_pred_bounds_ = cur_pred_bounds;

  current_ = true;
}

void TemporalVoxelLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !grid_) {
    return;
  }

  const double res = grid_->config().xy_resolution;
  for (const auto & entry : grid_->columns()) {
    const double wx = (static_cast<double>(entry.first.x) + 0.5) * res;
    const double wy = (static_cast<double>(entry.first.y) + 0.5) * res;
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!master_grid.worldToMap(wx, wy, mx, my)) {
      continue;
    }
    const int imx = static_cast<int>(mx);
    const int imy = static_cast<int>(my);
    if (imx >= min_i && imx < max_i && imy >= min_j && imy < max_j) {
      master_grid.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  for (const auto & disc : predicted_discs_) {
    const int cell_r = static_cast<int>(std::ceil(disc.radius / res));
    unsigned int cx = 0;
    unsigned int cy = 0;
    if (!master_grid.worldToMap(disc.x, disc.y, cx, cy)) {
      continue;
    }
    const double r2 = disc.radius * disc.radius;
    for (int dx = -cell_r; dx <= cell_r; ++dx) {
      const int imx = static_cast<int>(cx) + dx;
      if (imx < min_i || imx >= max_i) {continue;}
      for (int dy = -cell_r; dy <= cell_r; ++dy) {
        const int imy = static_cast<int>(cy) + dy;
        if (imy < min_j || imy >= max_j) {continue;}
        if ((dx * dx + dy * dy) * res * res <= r2) {
          master_grid.setCost(
            static_cast<unsigned int>(imx), static_cast<unsigned int>(imy),
            nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }
}

void TemporalVoxelLayer::publishMarkedCloud(const rclcpp::Time & stamp)
{
  if (!marked_cloud_pub_ || !marked_cloud_pub_->is_activated() || !grid_) {
    return;
  }
  const auto & voxels = grid_->voxels();
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = global_frame_;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(voxels.size());
  msg.is_dense = true;
  msg.is_bigendian = false;

  sensor_msgs::PointCloud2Modifier modifier(msg);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(voxels.size());

  sensor_msgs::PointCloud2Iterator<float> out_x(msg, "x");
  sensor_msgs::PointCloud2Iterator<float> out_y(msg, "y");
  sensor_msgs::PointCloud2Iterator<float> out_z(msg, "z");
  const double xy_res = grid_->config().xy_resolution;
  const double z_res = grid_->config().z_resolution;
  for (const auto & entry : voxels) {
    *out_x = static_cast<float>((static_cast<double>(entry.first.x) + 0.5) * xy_res);
    *out_y = static_cast<float>((static_cast<double>(entry.first.y) + 0.5) * xy_res);
    *out_z = static_cast<float>((static_cast<double>(entry.first.z) + 0.5) * z_res);
    ++out_x;
    ++out_y;
    ++out_z;
  }
  marked_cloud_pub_->publish(msg);
}

}  // namespace my_nav2_costmap

PLUGINLIB_EXPORT_CLASS(my_nav2_costmap::TemporalVoxelLayer, nav2_costmap_2d::Layer)
