# Accepted keyframe only. header.frame_id is the continuous mapping frame (odom).
std_msgs/Header header
uint64 id
# Full SE(3) T_mapping_lidar, not the flattened navigation base pose.
geometry_msgs/Pose pose
# Self-filtered finite points in cloud.header.frame_id (lidar); includes ground.
# cloud.header.stamp must equal header.stamp.
sensor_msgs/PointCloud2 cloud
