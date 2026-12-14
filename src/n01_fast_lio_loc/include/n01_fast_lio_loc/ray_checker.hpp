#pragma once
#include "n01_fast_lio_loc/voxel_gaussian_map.hpp"
#include <Eigen/Core>
#include <cstdint>
#include <vector>
namespace n01_fast_lio_loc {
class OccupancyRayChecker {
 public:
  explicit OccupancyRayChecker(const VoxelGaussianMap &map, double resolution=0.25);
  double checkRays(const Eigen::Vector3d &origin,
                   const VoxelGaussianMap::PointVector &scan_pts_map) const;
 private:
  bool inside(int x,int y,int z) const;
  uint8_t at(int x,int y,int z) const;
  double res_; int nx_{0},ny_{0},nz_{0}, ox_{0},oy_{0},oz_{0};
  const VoxelGaussianMap *map_{nullptr};
  std::vector<uint8_t> grid_;
};
}  // namespace n01_fast_lio_loc
