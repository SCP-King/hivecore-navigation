#pragma once
#include "n01_fast_lio_loc/ray_checker.hpp"
#include <string>
#include <cstdint>
#include <vector>
namespace n01_fast_lio_loc {
enum class GlobalStatus { LOCKED, AMBIGUOUS, REJECTED };
struct GlobalHypothesis { Pose4D pose; double occupancy_score{0}; AlignmentMetrics metrics; };
struct GlobalResult { GlobalStatus status{GlobalStatus::REJECTED}; std::vector<GlobalHypothesis> hypotheses; double elapsed_ms{0}; };
class BBS3DGlobal {
 public:
  BBS3DGlobal(const VoxelGaussianMap &map, const OccupancyRayChecker &rays);
  GlobalResult searchGlobal(const VoxelGaussianMap::PointVector &scan, int top_k=10) const;
  GlobalResult searchLocal(const VoxelGaussianMap::PointVector &scan,
                           const Pose4D &prior_pose, double xy_radius_m=3.5,
                           double yaw_radius_rad=0.65) const;
  GlobalResult tryPrior(const VoxelGaussianMap::PointVector &scan,
                        const Pose4D &prior_pose) const;
  GlobalResult search(const VoxelGaussianMap::PointVector &scan, int top_k=10) const {
    return searchGlobal(scan, top_k);
  }
 private:
  struct OccupancyGrid {
    int ox{0},oy{0},oz{0},nx{0},ny{0},nz{0};std::vector<uint8_t> cells;
    bool contains(int x,int y,int z) const {
      if(x<ox||y<oy||z<oz||x>=ox+nx||y>=oy+ny||z>=oz+nz)return false;
      return cells[(static_cast<size_t>(z-oz)*ny+(y-oy))*nx+(x-ox)]!=0;
    }
  };
  GlobalResult searchWindow(const VoxelGaussianMap::PointVector &, double min_x,
                            double max_x, double min_y, double max_y,
                            const std::vector<int> &yaw_bins, int top_k,
                            int refine_k) const;
  double score(const VoxelGaussianMap::PointVector &, double x,double y,double z,
               double yaw,int level) const;
  const VoxelGaussianMap &map_; const OccupancyRayChecker &rays_;
  OccupancyGrid pyramid_[4];
};
const char *toString(GlobalStatus s);
}  // namespace n01_fast_lio_loc
