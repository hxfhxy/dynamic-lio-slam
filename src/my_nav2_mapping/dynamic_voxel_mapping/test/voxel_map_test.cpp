#include "dynamic_voxel_mapping/voxel_map.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

using namespace dynamic_voxel_mapping;

namespace
{
Cloud background()
{
  Cloud cloud;
  // Supply enough real returns, but no measured return in the forward,
  // positive-elevation direction tested below.
  for (int y = -20; y <= 20; ++y) {
    for (int z = 0; z < 8; ++z) {
      cloud.emplace_back(-4.0f, y * .1f, z * .1f);
    }
  }
  return cloud;
}

bool hasPoint(const Cloud & cloud, float x)
{
  return std::any_of(cloud.begin(), cloud.end(), [x](const auto & p) {
    return std::abs(p.x - x) < .04f && std::abs(p.y) < .04f &&
      std::abs(p.z - .2f) < .04f;
  });
}
}  // namespace

int main()
{
  const auto pose = Eigen::Isometry3d::Identity();
  VoxelMap finite({.05, 10000, ClearingMode::FiniteReturns});
  VoxelMap legacy({.05, 10000, ClearingMode::LegacyOpenSky});
  VoxelMap raw({.05, 10000, ClearingMode::Disabled});
  auto first = background();
  first.emplace_back(2.f, 0.f, .2f);
  for (auto * map : {&finite, &legacy, &raw}) {
    map->addScan(first, pose);
    for (int i = 0; i < 2; ++i) {map->addScan(background(), pose);}
  }
  // Missing returns cannot prove clearance. The previous behavior did erase
  // this point. A measured return on the same ray now supplies evidence.
  if (!hasPoint(*finite.centroids(), 2.f) ||
    hasPoint(*legacy.centroids(), 2.f) || !hasPoint(*raw.centroids(), 2.f))
  {
    std::cerr << "Unknown-space preservation failed\n";
    return EXIT_FAILURE;
  }
  auto observed = background();
  observed.emplace_back(4.f, 0.f, .4f);
  finite.addScan(observed, pose);
  if (!hasPoint(*finite.centroids(), 2.f)) {return EXIT_FAILURE;}
  finite.addScan(observed, pose);
  if (hasPoint(*finite.centroids(), 2.f)) {
    std::cerr << "Finite return clearance failed\n";
    return EXIT_FAILURE;
  }
  const auto stale = finite.prepare(observed, pose);
  finite.addScan(observed, pose);
  try {
    finite.integrate(observed, pose, stale);
    std::cerr << "Stale preflight was accepted\n";
    return EXIT_FAILURE;
  } catch (const std::invalid_argument &) {}
  std::cout << "Unknown-space preservation, finite-ray clearance and preflight validation passed\n";
}
