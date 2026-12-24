#include "dynamic_voxel_mapping/voxel_map.hpp"
#include "dynamic_voxel_mapping/measured_points.hpp"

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

bool hasNear(const Cloud & cloud, const Eigen::Vector3d & target, double tolerance = .025)
{
  return std::any_of(cloud.begin(), cloud.end(), [&](const auto & p) {
    return (Eigen::Vector3d(p.x, p.y, p.z) - target).norm() < tolerance;
  });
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
  // A previously persistent voxel can become free. A nearby return in the
  // same angular bin is insufficient unless its ray crosses the exact voxel.
  VoxelMap adaptive({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
  VoxelMap baseline({.05, 10000, ClearingMode::FiniteReturns});
  const Eigen::Vector3d stable_target(6.01, .01, .21);
  auto stable = background();
  stable.emplace_back(stable_target.x(), stable_target.y(), stable_target.z());
  for (auto * map : {&adaptive, &baseline}) {
    for (int i = 0; i < 4; ++i) {map->addScan(stable, pose);}
    for (int i = 0; i < 6; ++i) {map->addScan(background(), pose);}
  }
  auto nearby_beam = background();
  nearby_beam.emplace_back(8.0f, .12f, .28f);
  for (int i = 0; i < 6; ++i) {adaptive.addScan(nearby_beam, pose);}
  if (!hasNear(*adaptive.centroids(), stable_target)) {
    std::cerr << "An adjacent beam or unknown direction erased a persistent voxel\n";
    return EXIT_FAILURE;
  }
  auto crossing = background();
  const Eigen::Vector3d farther = stable_target * 1.5;
  crossing.emplace_back(farther.x(), farther.y(), farther.z());
  for (auto * map : {&adaptive, &baseline}) {
    for (int i = 0; i < 5; ++i) {map->addScan(crossing, pose);}
  }
  if (hasNear(*adaptive.centroids(), stable_target) ||
    !hasNear(*baseline.centroids(), stable_target))
  {
    std::cerr << "Persistent obstacle revalidation failed\n";
    return EXIT_FAILURE;
  }

  // Semi-static object staying for 50 frames and then leaving must clear on the
  // 6th cumulative exact-ray pass (even with intermittent missing-beam gaps),
  // while re-hitting a static object resets clear_misses so it survives.
  {
    VoxelMap semi({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
    for (int i = 0; i < 50; ++i) {semi.addScan(stable, pose);}
    for (int pass = 1; pass <= 5; ++pass) {
      semi.addScan(crossing, pose);
      if (pass % 2 == 0) {semi.addScan(background(), pose);}  // beam gap must not reset
      if (!hasNear(*semi.centroids(), stable_target)) {
        std::cerr << "Semi-static voxel cleared too early on pass " << pass << "\n";
        return EXIT_FAILURE;
      }
    }
    semi.addScan(crossing, pose);  // 6th cumulative exact-ray pass
    if (hasNear(*semi.centroids(), stable_target)) {
      std::cerr << "Semi-static 50-frame voxel failed to clear on 6th exact-ray pass\n";
      return EXIT_FAILURE;
    }

    VoxelMap rehit_static({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
    for (int i = 0; i < 50; ++i) {rehit_static.addScan(stable, pose);}
    for (int i = 0; i < 3; ++i) {rehit_static.addScan(crossing, pose);}
    rehit_static.addScan(stable, pose);  // re-hit resets clear_misses
    for (int i = 0; i < 3; ++i) {rehit_static.addScan(crossing, pose);}
    if (!hasNear(*rehit_static.centroids(), stable_target)) {
      std::cerr << "Static voxel erased despite re-hit resetting clear_misses\n";
      return EXIT_FAILURE;
    }
  }

  // The mean of two unobstructed rays would falsely cross the old voxel.
  // Both the measured sample and a repeated boundary graze must leave it alone.
  {
    const Eigen::Vector3d target(6.025, .025, .225);
    Cloud occupied = background();
    occupied.emplace_back(6.025f, .025f, .225f);
    Cloud pair = background();
    pair.emplace_back(9.51f, .060f, .307f);
    pair.emplace_back(9.51f, .091f, .343f);
    const auto sampled = measuredVoxelSample(pair, .05);
    if (sampled->size() + 1 != pair.size() ||
      (sampled->back().y != .060f && sampled->back().y != .091f))
    {
      std::cerr << "Sampling must keep an original return\n";
      return EXIT_FAILURE;
    }
    auto survives = [&](const Cloud & test) {
        VoxelMap grid({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
        for (int i = 0; i < 50; ++i) {grid.addScan(occupied, pose);}
        for (int i = 0; i < 6; ++i) {grid.addScan(test, pose);}
        return hasNear(*grid.centroids(), target);
      };
    auto beam = [](float y) {
        Cloud scan = background();
        scan.emplace_back(9.51f, y, .355f);
        return scan;
      };
    if (!survives(pair) || !survives(*sampled) || !survives(beam(0)) ||
      !survives(beam(.0008f)) || survives(beam(.0395f)))
    {
      std::cerr << "Measured rays and boundary clearance regression\n";
      return EXIT_FAILURE;
    }
  }

  // A real low return 11 cm above the floor must be eligible for clearance,
  // while the measured floor itself remains protected.
  Eigen::Isometry3d raised = Eigen::Isometry3d::Identity();
  raised.translation().z() = 1.;
  auto floor = background();
  for (int y = -20; y <= 20; ++y) {floor.emplace_back(-3.f, y*.1f, -1.f);}
  const Eigen::Vector3d low_sensor(4.01, .01, -.89);
  const Eigen::Vector3d low_world = raised * low_sensor;
  auto obstacle = floor;
  obstacle.emplace_back(low_sensor.x(), low_sensor.y(), low_sensor.z());
  VoxelMap low({.05, 10000, ClearingMode::AdaptiveFiniteReturns});
  low.addScan(obstacle, raised);
  auto floor_return = floor;
  const Eigen::Vector3d floor_hit = low_sensor / .89;
  floor_return.emplace_back(floor_hit.x(), floor_hit.y(), floor_hit.z());
  for (int i = 0; i < 2; ++i) {low.addScan(floor_return, raised);}
  if (hasNear(*low.centroids(), low_world) ||
    !hasNear(*low.centroids(), raised * floor_hit))
  {
    std::cerr << "Near-ground obstacle clearance or ground protection failed\n";
    return EXIT_FAILURE;
  }
  std::cout << "Unknown-space preservation, finite-ray clearance, stable-voxel & semi-static "
    "revalidation, near-ground protection and preflight validation passed\n";
}
