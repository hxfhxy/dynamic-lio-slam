#include "dynamic_voxel_mapping/voxel_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace dynamic_voxel_mapping
{
size_t VoxelMap::Hash::operator()(const Index & index) const
{
  size_t result = std::hash<int64_t>{}(index.x);
  for (const auto value : {index.y, index.z}) {
    result ^= std::hash<int64_t>{}(value) + 0x9e3779b9 + (result << 6) + (result >> 2);
  }
  return result;
}

VoxelMap::VoxelMap(Options options) : options_(options)
{
  if (!std::isfinite(options.voxel_leaf) || options.voxel_leaf <= 0 ||
    options.max_voxels == 0)
  {
    throw std::invalid_argument("Invalid voxel map resolution or capacity");
  }
}

VoxelMap::PreparedScan VoxelMap::prepare(
  const Cloud & cloud, const Eigen::Isometry3d & pose) const
{
  if (!pose.matrix().allFinite() ||
    (pose.rotation().transpose() * pose.rotation() - Eigen::Matrix3d::Identity()).norm() > .01 ||
    std::abs(pose.rotation().determinant() - 1.) > .01)
  {
    throw std::invalid_argument("Invalid sensor pose");
  }
  const double leaf = options_.voxel_leaf;
  const size_t limit = options_.max_voxels;
  PreparedScan prepared;
  prepared.owner = this;
  prepared.scan_count = count;
  auto & incoming = prepared.cells;
  for (const auto & point : cloud) {
    const Eigen::Vector3d world = pose * Eigen::Vector3d(point.x, point.y, point.z);
    const Eigen::Vector3d index = (world / leaf).array().floor();
    if (!world.allFinite() || !index.allFinite() || (index.array().abs() > 1e12).any()) {
      throw std::invalid_argument("Non-finite or out-of-range map point");
    }
    auto & cell = incoming[Index{static_cast<int64_t>(index.x()),
      static_cast<int64_t>(index.y()), static_cast<int64_t>(index.z())}];
    cell.sum += world;
    ++cell.count;
  }
  size_t new_voxels = 0;
  for (const auto & entry : incoming) {new_voxels += voxels.count(entry.first) == 0;}
  if (voxels.size() > limit || new_voxels > limit - voxels.size()) {
    throw std::runtime_error("Global voxel capacity reached; save map and start a new session");
  }

  return prepared;
}

void VoxelMap::integrate(
  const Cloud & cloud, const Eigen::Isometry3d & pose, const PreparedScan & prepared)
{
  if (prepared.owner != this || prepared.scan_count != count) {
    throw std::invalid_argument("Prepared scan is stale or belongs to a different voxel map");
  }
  const double leaf = options_.voxel_leaf;
  const bool remove_dynamic = options_.clearing != ClearingMode::Disabled;
  const auto & incoming = prepared.cells;
  const int64_t width = std::max<int64_t>(1, std::ceil(5.0 / leaf));
  const auto tile = [width](int64_t v) {return v / width - (v % width < 0);};
  for (const auto & entry : incoming) {
    auto [it, inserted] = voxels.try_emplace(entry.first);
    if (inserted && remove_dynamic) {
      const auto & i = entry.first;
      candidates[{tile(i.x), tile(i.y), tile(i.z)}].push_back(&*it);
    }
    auto & cell = it->second;
    cell.sum += entry.second.sum;
    cell.count += entry.second.count;
    ++cell.keyframe_hits;
    cell.clear_misses = 0;
  }

  // Remove transient voxels using repeated visibility through their earlier positions.
  if (remove_dynamic && count > 0 && cloud.size() >= 50) {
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
    for (const auto & point : cloud) {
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

    // Estimate local ground height in the sensor frame to protect the ground on slopes.
    bool use_sensor_ground = false;
    double min_dyn_z_sensor = -1e9;
    if (near_z.size() >= 30) {
      const size_t p5_idx = near_z.size() / 20;
      std::nth_element(near_z.begin(), near_z.begin() + p5_idx, near_z.end());
      min_dyn_z_sensor = near_z[p5_idx] + 0.12;
      use_sensor_ground = true;
    }

    const Eigen::Vector3d sensor_pos = pose.translation();
    const int64_t sx = static_cast<int64_t>(std::floor(sensor_pos.x() / leaf));
    const int64_t sy = static_cast<int64_t>(std::floor(sensor_pos.y() / leaf));
    const int64_t sz = static_cast<int64_t>(std::floor(sensor_pos.z() / leaf));
    const int64_t clear_cells = static_cast<int64_t>(std::ceil(kClearMaxRange / leaf)) + 2;

    const Eigen::Isometry3d sensor_from_world = pose.inverse();
    const bool allow_sky_clear = options_.clearing == ClearingMode::LegacyOpenSky &&
      cloud.size() >= 100;
    const auto seenThrough = [&](Cell & cell) {
      const Eigen::Vector3d world_pt = cell.sum / static_cast<double>(cell.count);
      if (!use_sensor_ground && world_pt.z() < kMinDynamicHeight) {
        return false;
      }
      const Eigen::Vector3d ps = sensor_from_world * world_pt;
      if (use_sensor_ground && ps.z() < min_dyn_z_sensor) {
        return false;
      }
      const double r_vox = ps.norm();
      if (r_vox < kClearMinRange || r_vox > kClearMaxRange) {
        return false;
      }
      const double el = std::atan2(ps.z(), std::hypot(ps.x(), ps.y()));
      const double el_f = (el - kMinEl) * kElScale;
      if (el_f < -0.5 || el_f > static_cast<double>(kNumEl) - 0.5) {
        return false;
      }
      const int eb = std::clamp(static_cast<int>(std::lround(el_f)), 0, kNumEl - 1);
      const int ab = az_bin(std::atan2(ps.y(), ps.x()));
      double r_min = std::numeric_limits<double>::infinity();
      for (int da = -1; da <= 1; ++da) {
        int a = (ab + da + kNumAz) % kNumAz;
        r_min = std::min(r_min, static_cast<double>(range_img[static_cast<size_t>(eb * kNumAz + a)]));
      }
      // Only a measured return behind the voxel supplies clearance evidence.
      // The legacy mode exists solely for reproducing the earlier experiment.
      const bool seen_through =
        (std::isfinite(r_min) && r_min > r_vox + kVisibilityMargin) ||
        (allow_sky_clear && el >= kSkyClearMinEl && !std::isfinite(r_min));
      if (seen_through) {
        ++cell.clear_misses;
        if (cell.clear_misses >= 2 && cell.clear_misses > cell.keyframe_hits) {
          return true;
        }
      }
      return false;
    };
    // Visit only nearby, still unstable voxels, not the complete global map.
    for (auto x = tile(sx - clear_cells); x <= tile(sx + clear_cells); ++x) {
      for (auto y = tile(sy - clear_cells); y <= tile(sy + clear_cells); ++y) {
        for (auto z = tile(sz - clear_cells); z <= tile(sz + clear_cells); ++z) {
          auto found = candidates.find({x, y, z});
          if (found == candidates.end()) {continue;}
          auto & entries = found->second;
          entries.erase(std::remove_if(entries.begin(), entries.end(), [&](auto * entry) {
            if (entry->second.keyframe_hits >= 4) {return true;}
            if (incoming.count(entry->first) || !seenThrough(entry->second)) {return false;}
            const auto key = entry->first;
            voxels.erase(key);
            return true;
          }), entries.end());
          if (entries.empty()) {candidates.erase(found);}
        }
      }
    }
  }
  ++count;
}

void VoxelMap::addScan(const Cloud & cloud, const Eigen::Isometry3d & pose)
{
  const auto prepared = prepare(cloud, pose);
  integrate(cloud, pose, prepared);
}

Cloud::Ptr VoxelMap::centroids(uint64_t min_points) const
{
  auto cloud = std::make_shared<Cloud>();
  cloud->reserve(voxels.size());
  for (const auto & entry : voxels) {
    if (entry.second.count < min_points) {continue;}
    const Eigen::Vector3d point = entry.second.sum / entry.second.count;
    cloud->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
  }
  if (cloud->empty() && !voxels.empty() && min_points > 1) {return centroids(1);}
  return cloud;
}

}  // namespace dynamic_voxel_mapping
