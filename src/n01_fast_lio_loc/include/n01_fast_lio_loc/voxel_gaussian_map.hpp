#pragma once
#include "n01_fast_lio_loc/types.hpp"
#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace n01_fast_lio_loc {
struct VoxelGaussian {
  Eigen::Vector3d mean{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity()}, info{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
  uint32_t count{0}; bool planar{false};
};

class VoxelGaussianMap {
 public:
  using PointVector = std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>;
  bool load(const std::string &pcd_path, std::string *error=nullptr);
  std::pair<Eigen::Isometry3d, AlignmentMetrics> align(
      const PointVector &scan_pts, const Eigen::Isometry3d &init_pose,
      bool coarse_to_fine=true, bool allow_z_adjust=true, bool tracking_mode=false) const;
  AlignmentMetrics evaluateContinuous(const PointVector &scan_pts,
                                      const Eigen::Isometry3d &pose, bool tracking_mode=false) const;
  double localFloorZ(double x, double y) const;
  double scanFloorZ(const PointVector &scan) const;
  const PointVector &rawPoints() const { return raw_points_; }
  const PointVector &structurePoints() const { return structure_points_; }
  const GroundPlane &groundPlane() const { return ground_; }
  Eigen::Vector3d minBound() const { return min_bound_; }
  Eigen::Vector3d maxBound() const { return max_bound_; }
  struct GridMap {
    double voxel{0.15};
    int ox{0}, oy{0}, oz{0}, nx{0}, ny{0}, nz{0};
    std::vector<int32_t> index_grid;
    std::vector<VoxelGaussian, Eigen::aligned_allocator<VoxelGaussian>> voxels;
    const VoxelGaussian *at(int x, int y, int z) const {
      if (x < ox || y < oy || z < oz || x >= ox + nx || y >= oy + ny || z >= oz + nz)
        return nullptr;
      const size_t i = (static_cast<size_t>(z - oz) * ny + (y - oy)) * nx + (x - ox);
      const int32_t vi = index_grid[i];
      return vi < 0 ? nullptr : &voxels[static_cast<size_t>(vi)];
    }
  };
  const GridMap &fineVoxels() const { return fine_; }
  static int64_t pack(int ix, int iy, int iz);
  static void unpack(int64_t key, int &ix, int &iy, int &iz);
 private:
  PointVector downsample(const PointVector &, double leaf, size_t cap=2500) const;
  GridMap buildMap(const PointVector &, double voxel) const;
  const VoxelGaussian *nearestVoxel(const GridMap &, double voxel, const Eigen::Vector3d &q,
                                    int radius, Eigen::Vector3d *residual=nullptr) const;
  void optimize(const PointVector &, const GridMap &, double voxel, int iterations,
                bool allow_z, double scan_floor, Eigen::Isometry3d &) const;
  PointVector raw_points_, structure_points_;
  GridMap coarse_, fine_;
  std::unordered_map<int64_t,double> floors_;
  GroundPlane ground_; double global_floor_{0};
  Eigen::Vector3d min_bound_{Eigen::Vector3d::Zero()}, max_bound_{Eigen::Vector3d::Zero()};
};
}  // namespace n01_fast_lio_loc
