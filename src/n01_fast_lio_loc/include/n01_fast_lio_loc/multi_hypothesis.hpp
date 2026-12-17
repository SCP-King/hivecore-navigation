#pragma once
#include "n01_fast_lio_loc/bbs3d_global.hpp"
namespace n01_fast_lio_loc {
struct TrackedHypothesis { Pose4D pose; double weight{0}; AlignmentMetrics metrics; };
class MultiHypothesisTracker {
 public:
  MultiHypothesisTracker(const VoxelGaussianMap &map, const OccupancyRayChecker &rays)
      : map_(map), rays_(rays) {}
  void initialize(const std::vector<GlobalHypothesis> &candidates);
  void update(const Eigen::Isometry3d &relative_odometry,
              const VoxelGaussianMap::PointVector &scan);
  bool locked() const;
  const std::vector<TrackedHypothesis> &hypotheses() const { return hypotheses_; }
 private:
  const VoxelGaussianMap &map_; const OccupancyRayChecker &rays_;
  std::vector<TrackedHypothesis> hypotheses_;
};
}  // namespace n01_fast_lio_loc
