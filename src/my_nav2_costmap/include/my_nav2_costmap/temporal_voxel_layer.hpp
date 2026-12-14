#ifndef MY_NAV2_COSTMAP__TEMPORAL_VOXEL_LAYER_HPP_
#define MY_NAV2_COSTMAP__TEMPORAL_VOXEL_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose_array.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "my_nav2_costmap/temporal_voxel_grid.hpp"

namespace my_nav2_costmap
{

class TemporalVoxelLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  TemporalVoxelLayer() = default;
  ~TemporalVoxelLayer() override = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return true;}

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;

  void clearArea(int start_x, int start_y, int end_x, int end_y, bool invert) override;

private:
  struct PredictedDisc
  {
    double x{0.0};
    double y{0.0};
    double radius{0.20};
  };

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void onDynamicClusters(const geometry_msgs::msg::PoseArray::SharedPtr msg);
  void publishMarkedCloud(const rclcpp::Time & stamp);

  std::string topic_{"/points"};
  std::string dynamic_clusters_topic_;
  std::string global_frame_;
  std::string robot_base_frame_;
  bool rolling_window_{false};
  bool publish_marked_cloud_{false};
  double transform_tolerance_{0.5};
  double prediction_horizon_{0.0};
  double prediction_step_{0.20};
  double min_prediction_speed_{0.14};
  double max_prediction_dist_{0.45};
  double last_scan_stamp_s_{-1.0};

  std::unique_ptr<TemporalVoxelGrid> grid_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::PointCloud2::SharedPtr pending_cloud_;
  bool has_pending_cloud_{false};
  geometry_msgs::msg::PoseArray::SharedPtr latest_clusters_;
  std::vector<PredictedDisc> predicted_discs_;
  DirtyBounds last_pred_bounds_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr clusters_sub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr marked_cloud_pub_;
};

}  // namespace my_nav2_costmap

#endif  // MY_NAV2_COSTMAP__TEMPORAL_VOXEL_LAYER_HPP_
