#include "my_nav2_mapping/mapping_session.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

namespace my_nav2_mapping
{
namespace fs = std::filesystem;
namespace
{
fs::path temporaryDirectory(const fs::path & parent, const std::string & prefix)
{
  fs::create_directories(parent);
  std::string pattern = (parent / (prefix + "XXXXXX")).string();
  std::vector<char> buffer(pattern.begin(), pattern.end());
  buffer.push_back('\0');
  if (!::mkdtemp(buffer.data())) {throw std::runtime_error("Cannot create directory in " + parent.string());}
  return fs::path(buffer.data());
}

std::string name(uint64_t id)
{
  std::ostringstream stream;
  stream << std::setfill('0') << std::setw(12) << id;
  return stream.str();
}

void writeYaml(const fs::path & file, const YAML::Node & value)
{
  std::ofstream stream;
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.open(file);
  stream << value << '\n';
  stream.close();
}

YAML::Node recordYaml(const ArchivedKeyframe & record, const std::string & frame)
{
  YAML::Node value;
  value["id"] = record.id;
  value["stamp_ns"] = record.stamp_ns;
  value["frame_id"] = frame;
  value["sensor_frame"] = record.sensor_frame;
  const Eigen::Quaterniond q(record.pose.rotation());
  value["translation"] = std::vector<double>{record.pose.translation().x(),
    record.pose.translation().y(), record.pose.translation().z()};
  value["quaternion_xyzw"] = std::vector<double>{q.x(), q.y(), q.z(), q.w()};
  return value;
}

ArchivedKeyframe readRecord(const fs::path & directory, const std::string & frame, uint64_t id)
{
  const auto value = YAML::LoadFile((directory / "pose.yaml").string());
  ArchivedKeyframe record;
  record.id = value["id"].as<uint64_t>();
  record.stamp_ns = value["stamp_ns"].as<int64_t>();
  record.sensor_frame = value["sensor_frame"].as<std::string>();
  const auto t = value["translation"].as<std::vector<double>>();
  const auto q = value["quaternion_xyzw"].as<std::vector<double>>();
  if (record.id != id || value["frame_id"].as<std::string>() != frame ||
    t.size() != 3 || q.size() != 4 || record.stamp_ns < 0 || record.sensor_frame.empty() ||
    !fs::is_regular_file(directory / "cloud.pcd"))
  {throw std::runtime_error("Invalid archived keyframe " + directory.string());}
  Eigen::Quaterniond rotation(q[3], q[0], q[1], q[2]);
  if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1) > 0.01) {
    throw std::runtime_error("Invalid archived rotation");
  }
  record.pose = Eigen::Isometry3d::Identity();
  record.pose.translation() = Eigen::Vector3d(t[0], t[1], t[2]);
  record.pose.linear() = rotation.normalized().toRotationMatrix();
  if (!record.pose.matrix().allFinite()) {throw std::runtime_error("Invalid archived pose");}
  record.directory = directory;
  return record;
}
}  // namespace

size_t MappingSession::Hash::operator()(const Index & index) const
{
  size_t result = std::hash<int64_t>{}(index.x);
  for (const auto value : {index.y, index.z}) {
    result ^= std::hash<int64_t>{}(value) + 0x9e3779b9 + (result << 6) + (result >> 2);
  }
  return result;
}

MappingSession::MappingSession(std::string frame, double leaf, size_t max_voxels,
  const fs::path & archive_directory, bool remove_dynamic_voxels, uint64_t min_voxel_points)
: frame_(std::move(frame)), voxel_leaf_(leaf), max_voxels_(max_voxels),
  remove_dynamic_voxels_(remove_dynamic_voxels),
  min_voxel_points_(std::max<uint64_t>(1, min_voxel_points))
{
  if (frame_.empty() || !std::isfinite(leaf) || leaf <= 0 || max_voxels == 0) {
    throw std::invalid_argument("Invalid map frame, voxel size or capacity");
  }
  if (archive_directory.empty()) {
    directory_ = temporaryDirectory(fs::temp_directory_path(), "my_nav2_mapping_");
  } else {
    directory_ = fs::absolute(archive_directory).lexically_normal();
    fs::create_directories(directory_.parent_path());
    if (!fs::create_directory(directory_)) {
      throw std::runtime_error("Archive directory already exists; use a new session directory");
    }
  }
  fs::create_directory(directory_ / "keyframes");
  YAML::Node session;
  session["format_version"] = 1;
  session["frame_id"] = frame_;
  session["voxel_leaf"] = leaf;
  writeYaml(directory_ / "session.yaml", session);
}

void MappingSession::add(const Keyframe & frame)
{
  if (frame.id != keyframes_.size() || frame.stamp_ns < 0 || frame.sensor_frame.empty() ||
    !frame.pose.matrix().allFinite() ||
    (frame.pose.rotation().transpose() * frame.pose.rotation() - Eigen::Matrix3d::Identity()).norm() > 0.01 ||
    std::abs(frame.pose.rotation().determinant() - 1) > 0.01 || !frame.cloud || frame.cloud->empty() ||
    (!keyframes_.empty() && (frame.stamp_ns <= keyframes_.back().stamp_ns ||
    frame.sensor_frame != keyframes_.back().sensor_frame)))
  {throw std::invalid_argument("Keyframes must start at id 0, be consecutive, finite and time ordered");}

  Voxels incoming;
  for (const auto & point : *frame.cloud) {
    const Eigen::Vector3d world = frame.pose * Eigen::Vector3d(point.x, point.y, point.z);
    const Eigen::Vector3d index = (world / voxel_leaf_).array().floor();
    if (!world.allFinite() || !index.allFinite() || (index.array().abs() > 1e12).any()) {
      throw std::invalid_argument("Non-finite or out-of-range map point");
    }
    auto & cell = incoming[Index{static_cast<int64_t>(index.x()),
      static_cast<int64_t>(index.y()), static_cast<int64_t>(index.z())}];
    cell.sum += world;
    ++cell.count;
  }
  size_t new_voxels = 0;
  for (const auto & entry : incoming) {new_voxels += voxels_.count(entry.first) == 0;}
  if (new_voxels > max_voxels_ - voxels_.size()) {
    throw std::runtime_error("Global voxel capacity reached; save map and start a new session");
  }

  const auto final = directory_ / "keyframes" / name(frame.id);
  const auto staging = temporaryDirectory(directory_ / "keyframes", ".frame_");
  ArchivedKeyframe record{frame.id, frame.stamp_ns, frame.sensor_frame, frame.pose, final};
  try {
    if (pcl::io::savePCDFileBinaryCompressed((staging / "cloud.pcd").string(), *frame.cloud) != 0) {
      throw std::runtime_error("Cannot archive keyframe cloud");
    }
    writeYaml(staging / "pose.yaml", recordYaml(record, frame_));
    fs::rename(staging, final);
  } catch (...) {fs::remove_all(staging); throw;}
  for (const auto & entry : incoming) {
    auto & cell = voxels_[entry.first];
    cell.sum += entry.second.sum;
    cell.count += entry.second.count;
    ++cell.keyframe_hits;
    cell.clear_misses = 0;
  }

  // 可选动态鬼影清理：仅对真实稠密扫描（>=50点）用球面深度图剔除仅出现少数帧且随后被多次穿透的动障体素
  if (remove_dynamic_voxels_ && !keyframes_.empty() && frame.cloud->size() >= 50) {
    constexpr int kNumAz = 360;
    constexpr int kNumEl = 24;
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;
    constexpr double kMinEl = -16.0 * kPi / 180.0;
    constexpr double kMaxEl = 15.0 * kPi / 180.0;
    constexpr double kSkyClearMinEl = -4.0 * kPi / 180.0;
    constexpr double kElScale = static_cast<double>(kNumEl - 1) / (kMaxEl - kMinEl);
    constexpr double kClearMinRange = 0.45;
    constexpr double kClearMaxRange = 10.0;
    constexpr double kVisibilityMargin = 0.25;
    constexpr double kMinDynamicHeight = 0.06;

    std::vector<float> range_img(static_cast<size_t>(kNumAz * kNumEl),
      std::numeric_limits<float>::infinity());
    std::vector<double> near_z;
    near_z.reserve(1024);
    auto az_bin = [](double az) {
        double norm = (az + kPi) / kTwoPi;
        norm -= std::floor(norm);
        return std::clamp(static_cast<int>(norm * kNumAz), 0, kNumAz - 1);
      };
    for (const auto & point : *frame.cloud) {
      const double rxy = std::hypot(point.x, point.y);
      const double r = std::hypot(rxy, point.z);
      if (!std::isfinite(r) || r < 0.25) {continue;}
      if (rxy >= 1.2 && rxy <= 6.0 && point.z < -0.15) {
        near_z.push_back(point.z);
      }
      const double el = std::atan2(point.z, rxy);
      const double el_f = (el - kMinEl) * kElScale;
      if (el_f < -0.5 || el_f > static_cast<double>(kNumEl) - 0.5) {continue;}
      const int eb = std::clamp(static_cast<int>(std::lround(el_f)), 0, kNumEl - 1);
      const int ab = az_bin(std::atan2(point.y, point.x));
      float & slot = range_img[static_cast<size_t>(eb * kNumAz + ab)];
      if (static_cast<float>(r) < slot) {slot = static_cast<float>(r);}
    }

    // 6-DoF 坡道/进楼下用当前关键帧近距地面相对高度保护地面点，不再写死绝对 world z
    bool use_sensor_ground = false;
    double min_dyn_z_sensor = -1e9;
    if (near_z.size() >= 30) {
      const size_t p5_idx = near_z.size() / 20;
      std::nth_element(near_z.begin(), near_z.begin() + p5_idx, near_z.end());
      min_dyn_z_sensor = near_z[p5_idx] + 0.12;
      use_sensor_ground = true;
    }

    const Eigen::Vector3d sensor_pos = frame.pose.translation();
    const int64_t sx = static_cast<int64_t>(std::floor(sensor_pos.x() / voxel_leaf_));
    const int64_t sy = static_cast<int64_t>(std::floor(sensor_pos.y() / voxel_leaf_));
    const int64_t sz = static_cast<int64_t>(std::floor(sensor_pos.z() / voxel_leaf_));
    const int64_t clear_cells = static_cast<int64_t>(std::ceil(kClearMaxRange / voxel_leaf_)) + 2;

    const Eigen::Isometry3d sensor_from_world = frame.pose.inverse();
    const bool allow_sky_clear = frame.cloud->size() >= 100;
    for (auto it = voxels_.begin(); it != voxels_.end(); ) {
      if (it->second.keyframe_hits >= 4 ||
        std::abs(it->first.x - sx) > clear_cells ||
        std::abs(it->first.y - sy) > clear_cells ||
        std::abs(it->first.z - sz) > clear_cells ||
        incoming.count(it->first) > 0)
      {
        ++it;
        continue;
      }
      const Eigen::Vector3d world_pt = it->second.sum / static_cast<double>(it->second.count);
      if (!use_sensor_ground && world_pt.z() < kMinDynamicHeight) {
        ++it;
        continue;
      }
      const Eigen::Vector3d ps = sensor_from_world * world_pt;
      if (use_sensor_ground && ps.z() < min_dyn_z_sensor) {
        ++it;
        continue;
      }
      const double r_vox = ps.norm();
      if (r_vox < kClearMinRange || r_vox > kClearMaxRange) {
        ++it;
        continue;
      }
      const double el = std::atan2(ps.z(), std::hypot(ps.x(), ps.y()));
      const double el_f = (el - kMinEl) * kElScale;
      if (el_f < -0.5 || el_f > static_cast<double>(kNumEl) - 0.5) {
        ++it;
        continue;
      }
      const int eb = std::clamp(static_cast<int>(std::lround(el_f)), 0, kNumEl - 1);
      const int ab = az_bin(std::atan2(ps.y(), ps.x()));
      double r_min = std::numeric_limits<double>::infinity();
      for (int da = -1; da <= 1; ++da) {
        int a = (ab + da + kNumAz) % kNumAz;
        r_min = std::min(r_min, static_cast<double>(range_img[static_cast<size_t>(eb * kNumAz + a)]));
      }
      // 真实稠密扫描在中高仰角允许开放天空 inf 射线清障；低仰角稀疏环区间仅认有限穿透，防误删静态低矮结构
      const bool seen_through =
        (std::isfinite(r_min) && r_min > r_vox + kVisibilityMargin) ||
        (allow_sky_clear && el >= kSkyClearMinEl && !std::isfinite(r_min));
      if (seen_through) {
        ++it->second.clear_misses;
        if (it->second.clear_misses >= 2 && it->second.clear_misses > it->second.keyframe_hits) {
          it = voxels_.erase(it);
          continue;
        }
      }
      ++it;
    }
  }
  keyframes_.push_back(std::move(record));
}

MapData MappingSession::data() const
{
  MapData result;
  result.frame = frame_;
  result.voxel_leaf = voxel_leaf_;
  result.keyframes = keyframes_;
  result.cloud = std::make_shared<Cloud>();
  result.cloud->reserve(voxels_.size());
  const bool apply_min_pts = (min_voxel_points_ > 1) && (keyframes_.size() >= min_voxel_points_);
  for (const auto & entry : voxels_) {
    if (apply_min_pts && entry.second.count < min_voxel_points_) {continue;}
    const Eigen::Vector3d point = entry.second.sum / entry.second.count;
    result.cloud->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
  }
  if (result.cloud->empty() && !voxels_.empty()) {
    for (const auto & entry : voxels_) {
      const Eigen::Vector3d point = entry.second.sum / entry.second.count;
      result.cloud->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
    }
  }
  return result;
}

fs::path saveSnapshot(const MapData & data, const fs::path & destination)
{
  if (!data.cloud || data.cloud->empty() || destination.empty()) {
    throw std::invalid_argument("Cannot save an empty map or empty destination");
  }
  const auto final = fs::absolute(destination).lexically_normal();
  if (fs::exists(final)) {throw std::runtime_error("Snapshot destination already exists");}
  const auto staging = temporaryDirectory(final.parent_path(), ".snapshot_");
  try {
    fs::create_directory(staging / "keyframes");
    if (pcl::io::savePCDFileBinaryCompressed((staging / "map.pcd").string(), *data.cloud) != 0) {
      throw std::runtime_error("Cannot save map.pcd");
    }
    YAML::Node metadata;
    metadata["format_version"] = 1;
    metadata["frame_id"] = data.frame;
    metadata["voxel_leaf"] = data.voxel_leaf;
    metadata["points"] = data.cloud->size();
    metadata["keyframe_ids"] = YAML::Node(YAML::NodeType::Sequence);
    for (const auto & frame : data.keyframes) {
      metadata["keyframe_ids"].push_back(frame.id);
      const auto output = staging / "keyframes" / name(frame.id);
      fs::create_directory(output);
      // 只复制明确的点云文件；不递归复制归档中的其他文件或嵌套快照。
      fs::copy_file(frame.directory / "cloud.pcd", output / "cloud.pcd");
      writeYaml(output / "pose.yaml", recordYaml(frame, data.frame));
    }
    writeYaml(staging / "metadata.yaml", metadata);
    fs::rename(staging, final);
  } catch (...) {fs::remove_all(staging); throw;}
  return final;
}

MapData loadMap(const fs::path & input, const std::string & fallback_frame, size_t max_points)
{
  MapData result;
  result.frame = fallback_frame;
  result.cloud = std::make_shared<Cloud>();
  const auto path = fs::absolute(input).lexically_normal();
  const bool bundle = fs::is_directory(path);
  YAML::Node metadata;
  if (bundle) {
    metadata = YAML::LoadFile((path / "metadata.yaml").string());
    if (metadata["format_version"].as<int>() != 1) {throw std::runtime_error("Unknown map format");}
    result.frame = metadata["frame_id"].as<std::string>();
    result.voxel_leaf = metadata["voxel_leaf"].as<double>();
    if (metadata["points"].as<size_t>() > max_points) {throw std::runtime_error("Map exceeds point capacity");}
    for (const auto id : metadata["keyframe_ids"].as<std::vector<uint64_t>>()) {
      auto record = readRecord(path / "keyframes" / name(id), result.frame, id);
      if (id != result.keyframes.size() || (!result.keyframes.empty() &&
        record.stamp_ns <= result.keyframes.back().stamp_ns))
      {throw std::runtime_error("Invalid snapshot keyframe ordering");}
      result.keyframes.push_back(std::move(record));
    }
  }
  if (result.frame.empty() || !std::isfinite(result.voxel_leaf) || result.voxel_leaf <= 0 ||
    pcl::io::loadPCDFile((bundle ? path / "map.pcd" : path).string(), *result.cloud) != 0 ||
    result.cloud->empty() || result.cloud->size() > max_points)
  {throw std::runtime_error("Invalid or empty PCD map");}
  for (const auto & point : *result.cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      throw std::runtime_error("PCD map contains non-finite points");
    }
  }
  if (bundle && metadata["points"].as<size_t>() != result.cloud->size()) {
    throw std::runtime_error("PCD and metadata point counts differ");
  }
  return result;
}
}  // namespace my_nav2_mapping
