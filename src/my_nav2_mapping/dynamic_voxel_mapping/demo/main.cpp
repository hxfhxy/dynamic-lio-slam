#include "dynamic_voxel_mapping/voxel_map.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>

using namespace dynamic_voxel_mapping;
namespace fs = std::filesystem;

namespace
{
constexpr double pi = 3.14159265358979323846;
constexpr int frames = 72;
constexpr double frame_time = .4;
constexpr double static_tolerance = .09;
constexpr uint64_t min_points = 2;

struct Box
{
  Eigen::Vector3d low, high;
};

Box box(double x, double y, double width, double depth, double height)
{
  return {{x - width / 2, y - depth / 2, 0.0},
    {x + width / 2, y + depth / 2, height}};
}

// Elevated sign over an open driveway. A controlled loss of returns after
// the first two scans stresses the distinction between unknown and free space.
const Box sign_panel{{.7, -5.72, 1.15}, {3.3, -5.62, 2.65}};
const Box sign_dropout_region{{.40, -5.80, .90}, {3.60, -5.55, 2.90}};

const std::vector<Box> walls{
  sign_panel,
  box(3.0, 4.8, 16.0, .24, 3.4),      // north facade
  box(11.0, .6, .24, 8.4, 3.6),       // east facade
  box(-5.0, -.6, .24, 8.4, 3.6),      // west facade
  box(-2.5, -4.8, 5.0, .24, 2.8),    // south wing
  box(7.8, -4.8, 6.2, .24, 3.0),     // south wing with central driveway
  box(2.4, 3.6, .65, .65, 2.8),
  box(7.5, 3.6, .65, .65, 2.8),
  box(-2.9, .1, .80, .8, 1.15),
  box(9.3, -.2, 1.1, .8, 1.25),
  box(5.5, -3.9, .22, .8, 2.2),      // narrow sign/pillar
  {{.8, 3.25, 1.15}, {1.7, 3.5, 2.1}}, // elevated small structure
};

std::vector<Box> movingObjects(int frame)
{
  std::vector<Box> objects;
  // Pedestrian crosses the courtyard toward the north facade.
  if (frame >= 5 && frame <= 28) {
    const double step = frame - 5;
    objects.push_back(box(3.7, -1.0 + .22 * step, .48, .48, 1.72));
  }
  // A low cart moves along the service lane and leaves the observation area.
  if (frame >= 12 && frame <= 43) {
    const double step = frame - 12;
    objects.push_back(box(-.9 + .30 * step, 1.65, .95, .62, 1.05));
  }
  // Another pedestrian moves in the opposite direction near the facade.
  if (frame >= 27 && frame <= 48) {
    const double step = frame - 27;
    objects.push_back(box(8.65, 4.2 - .22 * step, .48, .48, 1.78));
  }
  return objects;
}

Eigen::Isometry3d sensorPose(int frame)
{
  const double x = frame < 36 ? -2.4 + 10.1 * frame / 35. :
    7.7 - 10.1 * (frame - 36) / 35.;
  const double y = frame < 36 ? -2.15 : -1.70;
  const double yaw = frame < 36 ? 0.0 : pi;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, 1.0);
  pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

// Nearest physically visible ray intersection, including occlusion. Rays with
// no return contribute no xyz point to the scan.
double intersect(const Eigen::Vector3d & origin, const Eigen::Vector3d & direction,
  const Box & b)
{
  double entry = 0., exit = std::numeric_limits<double>::infinity();
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(direction[axis]) < 1e-12) {
      if (origin[axis] < b.low[axis] || origin[axis] > b.high[axis]) {
        return std::numeric_limits<double>::infinity();
      }
      continue;
    }
    double a = (b.low[axis] - origin[axis]) / direction[axis];
    double c = (b.high[axis] - origin[axis]) / direction[axis];
    if (a > c) {std::swap(a, c);}
    entry = std::max(entry, a);
    exit = std::min(exit, c);
    if (entry > exit) {return std::numeric_limits<double>::infinity();}
  }
  return entry > .1 ? entry : std::numeric_limits<double>::infinity();
}

struct Scan
{
  Cloud observed;
  Cloud static_reference;
  size_t dynamic_returns{0};
  size_t rays_without_return{0};
};

Scan simulate(int frame, const Eigen::Isometry3d & pose, const std::vector<Box> & objects)
{
  Scan result;
  const Eigen::Vector3d origin = pose.translation();
  constexpr double max_range = 18.;
  // 32 channels, 0.5 degree horizontal step, simulated from each keyframe.
  for (int ring = 0; ring < 32; ++ring) {
    const double elevation = (-16.0 + ring) * pi / 180.;
    const double ce = std::cos(elevation);
    for (int azimuth = 0; azimuth < 720; ++azimuth) {
      const double angle = azimuth * 2.0 * pi / 720.0 - pi;
      const Eigen::Vector3d local(ce * std::cos(angle), ce * std::sin(angle),
        std::sin(elevation));
      const Eigen::Vector3d direction = pose.linear() * local;
      double stat = std::numeric_limits<double>::infinity();
      // Floor of the courtyard and the pavement outside the driveway.
      if (direction.z() < -1e-9) {
        const double r = -origin.z() / direction.z();
        const Eigen::Vector3d point = origin + r * direction;
        if (point.x() >= -7 && point.x() <= 13 &&
          point.y() >= -6.5 && point.y() <= 6.0) {stat = r;}
      }
      for (const auto & b : walls) {stat = std::min(stat, intersect(origin, direction, b));}
      double dynamic = std::numeric_limits<double>::infinity();
      for (const auto & b : objects) {
        dynamic = std::min(dynamic, intersect(origin, direction, b));
      }
      // A fixed, deterministic drop pattern models missed returns in a
      // specular facade and between rings. Missing returns are unknown space.
      const bool panel_dropout = frame >= 2 &&
        std::isfinite(intersect(origin, direction, sign_dropout_region));
      const bool dropped = panel_dropout ||
        ((azimuth * 17 + ring * 13 + frame * 23) % 113 < 5) ||
        (frame >= 8 && frame < 32 && ring >= 12 &&
        direction.x() > .15 && direction.y() > .65 &&
        (azimuth + ring) % 5 == 0);
      if (!dropped && stat > .45 && stat <= max_range) {
        const Eigen::Vector3d p = stat * local;
        result.static_reference.emplace_back(p.x(), p.y(), p.z());
      }
      const double hit = std::min(stat, dynamic);
      if (dropped || hit <= .45 || hit > max_range) {
        ++result.rays_without_return;
        continue;
      }
      const Eigen::Vector3d p = hit * local;
      result.observed.emplace_back(p.x(), p.y(), p.z());
      if (dynamic < stat) {++result.dynamic_returns;}
    }
  }
  return result;
}

double boxSurfaceDistance(const Eigen::Vector3d & p, const Box & b)
{
  const Eigen::Vector3d outside = (b.low - p).cwiseMax(p - b.high).cwiseMax(0.0);
  double distance = outside.norm();
  if (distance == 0.0) {
    distance = (p - b.low).cwiseMin(b.high - p).minCoeff();
  }
  return distance;
}

bool onSign(const Eigen::Vector3d & p)
{
  return boxSurfaceDistance(p, sign_panel) <= .12;
}

double surfaceDistance(const Eigen::Vector3d & p)
{
  double best = std::numeric_limits<double>::infinity();
  if (p.x() >= -7.1 && p.x() <= 13.1 && p.y() >= -6.6 && p.y() <= 6.1) {
    best = std::abs(p.z());
  }
  for (const auto & b : walls) {
    best = std::min(best, boxSurfaceDistance(p, b));
  }
  return best;
}

struct Stats
{
  size_t points{0}, residual{0};
  double coverage{0.}, sign_coverage{0.};
};

Stats evaluate(const Cloud::Ptr & cloud, const Cloud::Ptr & reference)
{
  Stats s;
  s.points = cloud->size();
  for (const auto & p : *cloud) {
    if (surfaceDistance(Eigen::Vector3d(p.x, p.y, p.z)) > static_tolerance) {++s.residual;}
  }
  if (!cloud->empty() && !reference->empty()) {
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud);
    std::vector<int> index(1);
    std::vector<float> distance(1);
    size_t covered = 0, sign_total = 0, sign_covered = 0;
    for (const auto & q : *reference) {
      const bool match = tree.nearestKSearch(q, 1, index, distance) > 0 &&
        distance[0] <= .15f * .15f;
      if (match) {++covered;}
      if (onSign(Eigen::Vector3d(q.x, q.y, q.z))) {
        ++sign_total;
        if (match) {++sign_covered;}
      }
    }
    s.coverage = 100.0 * static_cast<double>(covered) / reference->size();
    if (sign_total) {s.sign_coverage = 100.0 * sign_covered / sign_total;}
  }
  return s;
}

void writeStats(std::ostream & os, const Stats & s)
{
  os << "{\"points\":" << s.points << ",\"residual\":" << s.residual
    << ",\"coverage\":" << std::fixed << std::setprecision(3) << s.coverage
    << ",\"sign_coverage\":" << s.sign_coverage << '}';
}

void writeBox(std::ostream & os, const Box & b)
{
  os << '[' << b.low.x() << ',' << b.low.y() << ',' << b.low.z() << ','
    << b.high.x() << ',' << b.high.y() << ',' << b.high.z() << ']';
}

// Compact visualization points in centimeters, colored using exact simulation
// geometry. Metrics always use every map point before this display sampling.
void writeView(std::ostream & os, const Cloud & cloud)
{
  const size_t step = std::max<size_t>(1, cloud.size() / 14000);
  os << '[';
  bool comma = false;
  for (size_t i = 0; i < cloud.size(); ++i) {
    const auto & p = cloud[i];
    const Eigen::Vector3d point(p.x, p.y, p.z);
    const bool residual = surfaceDistance(point) > static_tolerance;
    const bool sign = onSign(point);
    // Keep all residual and sign points in the display.
    if (!residual && !sign && i % step != 0) {continue;}
    if (comma) {os << ',';}
    comma = true;
    os << std::lround(p.x * 100.) << ',' << std::lround(p.y * 100.) << ','
      << std::lround(p.z * 100.) << ',' << (residual ? 1 : (sign ? 2 : 0));
  }
  os << ']';
}

void save(const fs::path & path, const Cloud::Ptr & cloud)
{
  if (pcl::io::savePCDFileBinaryCompressed(path.string(), *cloud) != 0) {
    throw std::runtime_error("Cannot save " + path.string());
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "Usage: dynamic_demo <new output directory>\n";
    return 1;
  }
  const fs::path out = argv[1];
  if (!fs::create_directories(out)) {
    std::cerr << "Output already exists; choose a new directory.\n";
    return 1;
  }
  constexpr double leaf = .05;
  std::array<VoxelMap, 3> maps{
    VoxelMap({leaf, 2000000, ClearingMode::Disabled}),
    VoxelMap({leaf, 2000000, ClearingMode::LegacyOpenSky}),
    VoxelMap({leaf, 2000000, ClearingMode::FiniteReturns})};
  VoxelMap truth({.10, 2000000, ClearingMode::Disabled});
  std::array<const char *, 3> names{"no_cleanup", "legacy", "finite_returns"};
  std::ofstream json(out / "replay.json"), csv(out / "metrics.csv");
  json.exceptions(std::ios::failbit | std::ios::badbit);
  csv.exceptions(std::ios::failbit | std::ios::badbit);
  json << "{\"frame_time\":" << frame_time << ",\"sign\":";
  writeBox(json, sign_panel);
  json << ",\"frames\":[";
  csv << "frame,time,mode,map_points,dynamic_residual_points,static_coverage_percent,"
    "sign_coverage_percent,dynamic_scan_returns,missing_rays\n";
  bool comma = false;
  for (int frame = 0; frame < frames; ++frame) {
    const auto pose = sensorPose(frame);
    const auto objects = movingObjects(frame);
    const auto scan = simulate(frame, pose, objects);
    truth.addScan(scan.static_reference, pose);
    for (auto & map : maps) {map.addScan(scan.observed, pose);}
    // Save one frame every 0.8 seconds plus the exact final frame.
    if (frame % 2 != 0 && frame != frames - 1) {continue;}
    const auto reference = truth.centroids(1);
    if (comma) {json << ',';}
    comma = true;
    const auto position = pose.translation();
    json << "{\"frame\":" << frame << ",\"t\":" << frame * frame_time
      << ",\"sensor\":[" << position.x() << ',' << position.y() << ',' << position.z()
      << "],\"objects\":[";
    for (size_t i = 0; i < objects.size(); ++i) {
      if (i) {json << ',';}
      writeBox(json, objects[i]);
    }
    json << "],\"dynamic_returns\":" << scan.dynamic_returns << ",\"maps\":[";
    for (size_t i = 0; i < maps.size(); ++i) {
      const auto cloud = maps[i].centroids(min_points);
      const auto stats = evaluate(cloud, reference);
      if (i) {json << ',';}
      json << "{\"statistics\":";
      writeStats(json, stats);
      json << ",\"xyz\":";
      writeView(json, *cloud);
      json << '}';
      csv << frame << ',' << frame * frame_time << ',' << names[i] << ',' << stats.points << ','
        << stats.residual << ',' << stats.coverage << ',' << stats.sign_coverage << ',' << scan.dynamic_returns << ','
        << scan.rays_without_return << '\n';
      if (frame == frames - 1) {
        save(out / (std::string(names[i]) + ".pcd"), cloud);
        std::cout << names[i] << ": ";
        writeStats(std::cout, stats);
        std::cout << '\n';
      }
    }
    json << "]}";
    if (frame == frames - 1) {save(out / "static_reference.pcd", reference);}
    if (frame % 12 == 0) {std::cout << "frame " << frame << '/' << frames << std::endl;}
  }
  json << "]}";
}
