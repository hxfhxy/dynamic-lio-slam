#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "dynamic_voxel_mapping/voxel_map.hpp"

namespace dynamic_voxel_mapping
{
// A centroid is suitable for surface fitting, but can invent a beam through an
// occluder. Keep the input return nearest each centroid, breaking ties by order.
inline Cloud::Ptr measuredVoxelSample(const Cloud & input, double leaf)
{
  if (!std::isfinite(leaf) || leaf <= 0) {
    throw std::invalid_argument("Invalid sampling resolution");
  }
  using Key = std::array<int64_t, 3>;
  struct Hash
  {
    size_t operator()(const Key & k) const
    {
      size_t h = 0;
      for (auto x : k) {
        h ^= std::hash<int64_t>{}(x) + 0x9e3779b9 + (h << 6) + (h >> 2);
      }
      return h;
    }
  };
  struct Group
  {
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    size_t count{0};
    double best{std::numeric_limits<double>::infinity()};
  };
  std::unordered_map<Key, size_t, Hash> indices;
  std::vector<Group> groups;
  std::vector<size_t> group_ids;
  indices.reserve(input.size());
  groups.reserve(input.size());
  group_ids.reserve(input.size());
  for (const auto & p : input) {
    const Eigen::Vector3d v(p.x, p.y, p.z);
    const Eigen::Vector3d k = (v / leaf).array().floor();
    if (!k.allFinite() || k.cwiseAbs().maxCoeff() > 1e12) {
      throw std::invalid_argument("Non-finite or out-of-range sample");
    }
    const Key key{static_cast<int64_t>(k.x()), static_cast<int64_t>(k.y()),
      static_cast<int64_t>(k.z())};
    const auto [it, inserted] = indices.try_emplace(key, groups.size());
    if (inserted) {groups.emplace_back();}
    auto & g = groups[it->second];
    g.center += v;
    ++g.count;
    group_ids.push_back(it->second);
  }
  for (auto & g : groups) {g.center /= static_cast<double>(g.count);}
  auto result = std::make_shared<Cloud>();
  result->header = input.header;
  result->sensor_origin_ = input.sensor_origin_;
  result->sensor_orientation_ = input.sensor_orientation_;
  result->resize(groups.size());
  for (size_t i = 0; i < input.size(); ++i) {
    const auto id = group_ids[i];
    auto & g = groups[id];
    const auto & p = input[i];
    const double d = (Eigen::Vector3d(p.x, p.y, p.z) - g.center).squaredNorm();
    if (d < g.best) {
      g.best = d;
      (*result)[id] = p;
    }
  }
  return result;
}
}  // namespace dynamic_voxel_mapping
