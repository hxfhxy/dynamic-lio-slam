#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <optional>

#include <Eigen/Geometry>

namespace my_nav2_frontend
{

// 底盘系角速度。配准拒帧时仍需从上次成功帧重新积分，查询不消耗数据。
class GyroBuffer
{
public:
  void add(int64_t stamp_ns, const Eigen::Vector3d & rate)
  {
    if (!rate.allFinite() || (!samples_.empty() && stamp_ns <= samples_.back().stamp)) {
      return;
    }
    samples_.push_back({stamp_ns, rate});
    if (samples_.size() > 1024) {samples_.pop_front();}
  }

  // 支持正向与反向时间查询（正向用于帧间旋转预测，双向用于雷达扫描帧内逐点去畸变）
  std::optional<Eigen::Matrix3d> rotation(int64_t start, int64_t end) const
  {
    if (start == end) {
      return Eigen::Matrix3d::Identity();
    }
    if (start > end) {
      const auto rev = rotation(end, start);
      if (!rev) {return std::nullopt;}
      return rev->transpose();
    }
    // 兼容实车 100~200 Hz 串口 IMU 偶发抖动与少量丢包，放宽到 45 ms。
    constexpr int64_t max_gap_ns = 45'000'000;
    if (samples_.size() < 2 || samples_.front().stamp > start ||
      samples_.back().stamp <= start || end - samples_.back().stamp > max_gap_ns)
    {
      return std::nullopt;
    }
    Eigen::Matrix3d result = Eigen::Matrix3d::Identity();
    for (size_t i = 1; i < samples_.size(); ++i) {
      const auto & left = samples_[i - 1];
      const auto & right = samples_[i];
      if (right.stamp <= start) {continue;}
      const auto gap = right.stamp - left.stamp;
      if (gap > max_gap_ns) {return std::nullopt;}
      const auto from = std::max(start, left.stamp);
      const auto to = std::min(end, right.stamp);
      // 取截断区间中点的线性插值，等价于对两端角速度做梯形积分。
      const double weight = ((from - left.stamp) + 0.5 * (to - from)) / gap;
      integrate(result, left.rate + weight * (right.rate - left.rate), to - from);
      if (to == end) {return result;}
    }
    integrate(result, samples_.back().rate, end - samples_.back().stamp);
    return result;
  }

private:
  static void integrate(Eigen::Matrix3d & result, const Eigen::Vector3d & rate, int64_t dt_ns)
  {
    const double speed = rate.norm();
    if (speed > 1e-12) {
      result *= Eigen::AngleAxisd(speed * dt_ns * 1e-9, rate / speed).toRotationMatrix();
    }
  }

  struct Sample
  {
    int64_t stamp;
    Eigen::Vector3d rate;
  };
  std::deque<Sample> samples_;
};

}  // namespace my_nav2_frontend
