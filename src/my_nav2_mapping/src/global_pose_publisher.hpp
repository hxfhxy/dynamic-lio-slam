#ifndef MY_NAV2_MAPPING__GLOBAL_POSE_PUBLISHER_HPP_
#define MY_NAV2_MAPPING__GLOBAL_POSE_PUBLISHER_HPP_

#include <mutex>
#include <optional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace my_nav2_mapping
{
// The frontend owns odom -> base. Publish the correction at exactly the same
// odometry stamps, independently of map rebuilding, disk I/O and registration.
class GlobalPosePublisher
{
public:
  GlobalPosePublisher(rclcpp::Node & node, std::string map, std::string odom, std::string base)
  : map_(std::move(map)), odom_(std::move(odom)), base_(std::move(base)), broadcaster_(node)
  {
    if (map_.empty() || odom_.empty() || base_.empty() ||
      map_ == odom_ || odom_ == base_ || map_ == base_)
    {throw std::invalid_argument("map, odom and base must be distinct TF frames");}
    publisher_ = node.create_publisher<geometry_msgs::msg::PoseStamped>("/localization/pose", 10);
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    subscription_ = node.create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 30, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        if (msg->header.frame_id != odom_ || msg->child_frame_id != base_) {return;}
        std::lock_guard<std::mutex> guard(mutex_);
        latest_ = msg;
        publish();
      }, options);
  }

  void set(const std::optional<Eigen::Isometry3d> & correction, int64_t stamp = 0,
    int64_t timeout_ns = 0)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    correction_ = correction;
    valid_from_ = stamp;
    timeout_ns_ = timeout_ns;
    if (!correction) {latest_.reset();}
    publish();
  }

  bool expired()
  {
    std::lock_guard<std::mutex> guard(mutex_);
    return latest_ && stale(rclcpp::Time(latest_->header.stamp).nanoseconds());
  }

private:
  bool stale(int64_t stamp) const
  {
    return timeout_ns_ > 0 && stamp - valid_from_ > timeout_ns_;
  }

  void publish()
  {
    if (!latest_ || !correction_) {return;}
    const auto stamp = rclcpp::Time(latest_->header.stamp).nanoseconds();
    if (stamp < valid_from_ || stamp <= last_sent_ || stale(stamp)) {return;}
    Eigen::Isometry3d odom_base;
    tf2::fromMsg(latest_->pose.pose, odom_base);
    if (!odom_base.matrix().allFinite()) {return;}
    auto tf = tf2::eigenToTransform(*correction_);
    tf.header.frame_id = map_;
    tf.header.stamp = latest_->header.stamp;
    tf.child_frame_id = odom_;
    broadcaster_.sendTransform(tf);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = tf.header;
    pose.pose = tf2::toMsg(*correction_ * odom_base);
    publisher_->publish(pose);
    last_sent_ = stamp;
  }

  std::string map_, odom_, base_;
  std::mutex mutex_;
  std::optional<Eigen::Isometry3d> correction_;
  int64_t valid_from_{0}, last_sent_{-1}, timeout_ns_{0};
  nav_msgs::msg::Odometry::ConstSharedPtr latest_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};
}  // namespace my_nav2_mapping
#endif
