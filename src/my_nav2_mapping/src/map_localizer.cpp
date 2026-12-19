#include "my_nav2_mapping/map_localizer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/Eigenvalues>
#include <pcl/io/pcd_io.h>

namespace my_nav2_mapping
{
namespace
{
bool usable(const Cloud & cloud)
{
  return cloud.size() >= 80 && std::all_of(cloud.begin(), cloud.end(), [](const auto & p) {
      return p.getVector3fMap().allFinite() && p.getVector3fMap().cwiseAbs().maxCoeff() < 1e6f;
    });
}
}  // namespace

MapLocalizer::MapLocalizer(const MapData & map, const LocalizationConfig & config)
: config_(config), index_(config.registration)
{
  const auto & reg = config.registration;
  if (config.candidates < 1 || config.confirmations < 1 || config.max_misses < 1 ||
    !(config.max_update_m > 0 && config.max_update_rad > 0 &&
    reg.gicp_voxel_leaf > 1e-4 && reg.gicp_max_correspondence_distance > 0 &&
    reg.verify_inlier_distance > 0 && reg.max_fitness_rmse > 0 &&
    reg.min_inlier_ratio > 0 && reg.min_inlier_ratio <= 1 &&
    reg.sc_global_max_distance > 0 && reg.sc_global_max_distance < 1 &&
    reg.sc_max_range > reg.sc_min_range))
  {
    throw std::invalid_argument("Invalid localization thresholds");
  }
  if (map.keyframes.empty()) {
    if (!map.cloud || !usable(*map.cloud)) {throw std::invalid_argument("Insufficient PCD geometry");}
    pcd_ = index_.voxelDownsample(*map.cloud, reg.gicp_voxel_leaf);
    if (pcd_->size() < 80) {throw std::invalid_argument("Too few PCD voxels for localization");}
    return;
  }
  for (const auto & kf : map.keyframes) {
    Cloud cloud;
    if (pcl::io::loadPCDFile((kf.directory / "cloud.pcd").string(), cloud) != 0 ||
      !usable(cloud))
    {
      throw std::runtime_error("Cannot index keyframe " + kf.directory.string());
    }
    index_.addKeyframe(cloud);
    poses_.push_back(kf.pose);
  }
}

void MapLocalizer::reset()
{
  correction_.reset();
  tentative_.reset();
  confirmations_ = misses_ = 0;
  last_stamp_ = -1;
}

const char * MapLocalizer::status() const
{
  if (correction_) {return misses_ ? "degraded" : "tracking";}
  if (tentative_) {return "verifying";}
  if (pcd_) {return "waiting_for_initialpose";}
  return misses_ ? "lost" : "searching";
}

std::optional<LocalizationMatch> MapLocalizer::update(
  const Keyframe & frame, const std::optional<Pose> & initial_map_sensor)
{
  if (frame.stamp_ns <= last_stamp_ || !frame.pose.matrix().allFinite()) {return std::nullopt;}
  if (initial_map_sensor) {reset();}
  last_stamp_ = frame.stamp_ns;
  std::optional<Pose> prediction = initial_map_sensor;
  if (correction_) {prediction = *correction_ * frame.pose;}
  if (tentative_) {prediction = *tentative_ * frame.pose;}
  const auto result = frame.cloud && usable(*frame.cloud) ?
    match(*frame.cloud, prediction, initial_map_sensor.has_value()) : std::nullopt;
  if (!result) {
    tentative_.reset();
    confirmations_ = 0;
    if (++misses_ >= config_.max_misses) {correction_.reset();}
    return std::nullopt;
  }
  misses_ = 0;
  const Pose correction = result->map_sensor * frame.pose.inverse();
  if (!correction_ && ++confirmations_ < config_.confirmations) {
    tentative_ = correction;
    return std::nullopt;
  }
  tentative_.reset();
  correction_ = correction;
  return result;
}

std::optional<LocalizationMatch> MapLocalizer::match(
  const Cloud & scan, const std::optional<Pose> & predicted, bool manual) const
{
  const auto & cfg = config_.registration;
  if (pcd_ && !predicted) {return std::nullopt;}
  const auto source = index_.voxelDownsample(scan, cfg.gicp_voxel_leaf);
  if (source->size() < 80) {return std::nullopt;}
  // A lone ground plane can score an excellent overlap at arbitrary x/y/yaw.
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
  for (const auto & p : *source) {
    const Eigen::Vector3d point = p.getVector3fMap().cast<double>();
    mean += point;
    second.noalias() += point * point.transpose();
  }
  mean /= source->size();
  const Eigen::Matrix3d covariance = second / source->size() - mean * mean.transpose();
  if (covariance.selfadjointView<Eigen::Lower>().eigenvalues().minCoeff() < 0.0025) {
    return std::nullopt;
  }
  struct Candidate {size_t id; double distance; double yaw;};
  std::vector<Candidate> candidates;
  if (pcd_) {
    candidates.push_back({0, 0, 0});
  } else if (predicted) {
    // Local tracking is seeded only by odometry and the last geometrically verified fix.
    auto nearest = std::min_element(poses_.begin(), poses_.end(), [&](const Pose & a, const Pose & b) {
        return (a.translation() - predicted->translation()).squaredNorm() <
               (b.translation() - predicted->translation()).squaredNorm();
      });
    candidates.push_back({static_cast<size_t>(nearest - poses_.begin()), 0, 0});
  } else {
    // No shared origin, time or keyframe numbering is assumed between recordings.
    const auto query = computeScanContext(scan, cfg);
    for (size_t i = 0; i < poses_.size(); ++i) {
      const auto [distance, yaw] = compareScanContext(index_.descriptor(i), query);
      if (distance <= cfg.sc_global_max_distance) {candidates.push_back({i, distance, yaw});}
    }
    std::sort(candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {
        return a.distance < b.distance;
      });
  }

  std::vector<Pose> tested;
  std::vector<LocalizationMatch> matches;
  for (const auto & c : candidates) {
    const Pose origin = pcd_ ? *predicted : poses_[c.id];
    if (std::any_of(tested.begin(), tested.end(), [&](const Pose & pose) {
          return (pose.translation() - origin.translation()).norm() < 2.0;
        })) {continue;}
    if (static_cast<int>(tested.size()) >= config_.candidates) {break;}
    tested.push_back(origin);
    Cloud::Ptr target;
    if (pcd_) {
      // Put the crop in the predicted sensor frame so the GICP tilt gate tests a relative rotation.
      target = std::make_shared<Cloud>();
      const auto inverse = origin.inverse().cast<float>();
      const double radius_sq = cfg.sc_max_range * cfg.sc_max_range;
      for (const auto & point : *pcd_) {
        const Eigen::Vector3f p = inverse * point.getVector3fMap();
        if (p.squaredNorm() < radius_sq) {target->emplace_back(p.x(), p.y(), p.z());}
      }
    } else {
      target = index_.buildCandidateSubmap(c.id, poses_.size() - 1, poses_);
    }
    Pose guess = Pose::Identity();
    if (predicted) {
      guess = origin.inverse() * *predicted;
    } else {
      guess.linear() = Eigen::AngleAxisd(c.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    Pose refined;
    double overlap = 0, rmse = 0;
    if (!index_.verifyWithGicp(target, source, guess, refined, overlap, rmse)) {continue;}
    const Pose delta = guess.inverse() * refined;
    const bool tracking = predicted && !manual;
    if (delta.translation().norm() > (tracking ? config_.max_update_m : 4.0) ||
      Eigen::AngleAxisd(delta.linear()).angle() > (tracking ? config_.max_update_rad : 0.6))
    {continue;}
    matches.push_back({origin * refined, overlap, rmse});
  }
  if (matches.empty()) {return std::nullopt;}
  const auto score = [](const LocalizationMatch & m) {return m.rmse / m.overlap;};
  std::sort(matches.begin(), matches.end(), [&](const auto & a, const auto & b) {
      return score(a) < score(b);
    });
  const auto & best = matches.front();
  for (size_t i = 1; i < matches.size(); ++i) {
    const auto delta = best.map_sensor.inverse() * matches[i].map_sensor;
    if (score(matches[i]) <= 1.10 * score(best) + 0.005 &&
      (delta.translation().norm() > 1.0 || Eigen::AngleAxisd(delta.linear()).angle() > 0.35))
    {return std::nullopt;}  // Geometrically indistinguishable places: wait for a new view.
  }
  return best;
}
}  // namespace my_nav2_mapping
