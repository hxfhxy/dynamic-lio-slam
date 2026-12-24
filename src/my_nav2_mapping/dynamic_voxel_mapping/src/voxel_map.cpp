#include "dynamic_voxel_mapping/voxel_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace dynamic_voxel_mapping
{
namespace
{
// Test the segment known to be free before a measured return against the
// world-coordinate voxel. A neighboring beam cannot clear an untouched voxel.
bool crossesVoxel(const Eigen::Vector3d & origin, const Eigen::Vector3d & direction,
  double free_length, const Eigen::Vector3d & lower, const Eigen::Vector3d & upper)
{
  double entry = 0.0;
  double exit = free_length;
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(direction[axis]) < 1e-10) {
      if (origin[axis] < lower[axis] || origin[axis] > upper[axis]) {return false;}
      continue;
    }
    double near = (lower[axis] - origin[axis]) / direction[axis];
    double far = (upper[axis] - origin[axis]) / direction[axis];
    if (near > far) {std::swap(near, far);}
    entry = std::max(entry, near);
    exit = std::min(exit, far);
    if (entry >= exit) {return false;}
  }
  return entry < exit;
}
}  // namespace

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
  const bool adaptive = options_.clearing == ClearingMode::AdaptiveFiniteReturns;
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
    constexpr double kGroundMargin = 0.12;
    constexpr double kAdaptiveGroundMargin = 0.05;
    // Cap effective occupancy inertia for adaptive exact-ray clearing so
    // semi-static objects that stay for many frames and later leave clear
    // after 6 cumulative exact-ray passes without being reset by beam gaps.
    constexpr uint32_t kMaxPersistentHits = 5;

    std::vector<float> range_img(static_cast<size_t>(kNumAz * kNumEl),
      std::numeric_limits<float>::infinity());
    // Store actual normalized directions and ranges in addition to the depth
    // image. Allocate beam buckets only when the adaptive mode needs them.
    std::vector<std::vector<Eigen::Vector4f>> rays;
    if (adaptive) {rays.resize(kNumAz * kNumEl);}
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
      if (adaptive) {
        rays[static_cast<size_t>(eb * kNumAz + ab)].emplace_back(
          point.x / r, point.y / r, point.z / r, r);
      }
    }

    // Estimate local ground height in the sensor frame to protect the ground on slopes.
    bool use_sensor_ground = false;
    double min_dyn_z_sensor = -1e9;
    if (near_z.size() >= 30) {
      const size_t p5_idx = near_z.size() / 20;
      std::nth_element(near_z.begin(), near_z.begin() + p5_idx, near_z.end());
      min_dyn_z_sensor = near_z[p5_idx] + (adaptive ? kAdaptiveGroundMargin : kGroundMargin);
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
    const auto seenThrough = [&](const Index & index, Cell & cell) {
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
        const bool near_ground = use_sensor_ground ?
          ps.z() < min_dyn_z_sensor + kGroundMargin - kAdaptiveGroundMargin :
          world_pt.z() < .15;
        if (adaptive && (cell.keyframe_hits >= 4 || near_ground)) {
          // Persistent and near-ground structures require stronger evidence:
          // a measured finite ray must traverse the actual voxel bounds.
          // Ignore tangent and near-face rays. At 5 cm, leave a 1 mm strip
          // on each face. This only changes clearance, never voxel membership.
          const double inset = 0.02 * leaf;
          const Eigen::Vector3d corner = leaf * Eigen::Vector3d(index.x, index.y, index.z);
          const Eigen::Vector3d lower = corner.array() + inset;
          const Eigen::Vector3d upper = corner.array() + (leaf - inset);
          bool confirmed = false;
          for (int de = -1; de <= 1 && !confirmed; ++de) {
            const int e = eb + de;
            if (e < 0 || e >= kNumEl) {continue;}
            for (int da = -1; da <= 1 && !confirmed; ++da) {
              const int a = (ab + da + kNumAz) % kNumAz;
              for (const auto & ray : rays[static_cast<size_t>(e * kNumAz + a)]) {
                const Eigen::Vector3d direction = pose.linear() * ray.head<3>().cast<double>();
                if (crossesVoxel(sensor_pos, direction, ray.w() - kVisibilityMargin, lower, upper)) {
                  confirmed = true;
                  break;
                }
              }
            }
          }
          if (!confirmed) {return false;}
        }
        ++cell.clear_misses;
        const uint32_t effective_hits = adaptive ?
          std::min(cell.keyframe_hits, kMaxPersistentHits) : cell.keyframe_hits;
        if (cell.clear_misses >= 2 && cell.clear_misses > effective_hits) {
          return true;
        }
      }
      return false;
    };
    // Visit nearby tiles. The historical modes stop revisiting four-hit
    // voxels; adaptive clearance keeps them eligible for later exact-ray evidence.
    for (auto x = tile(sx - clear_cells); x <= tile(sx + clear_cells); ++x) {
      for (auto y = tile(sy - clear_cells); y <= tile(sy + clear_cells); ++y) {
        for (auto z = tile(sz - clear_cells); z <= tile(sz + clear_cells); ++z) {
          auto found = candidates.find({x, y, z});
          if (found == candidates.end()) {continue;}
          auto & entries = found->second;
          entries.erase(std::remove_if(entries.begin(), entries.end(), [&](auto * entry) {
            if (!adaptive && entry->second.keyframe_hits >= 4) {return true;}
            if (incoming.count(entry->first) || !seenThrough(entry->first, entry->second)) {return false;}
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
    const Eigen::Vector3d point = entry.second.sum / static_cast<double>(entry.second.count);
    cloud->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
  }
  if (cloud->empty() && !voxels.empty() && min_points > 1) {return centroids(1);}
  return cloud;
}

}  // namespace dynamic_voxel_mapping
