#pragma once

// Pure C++ navigation controller & replan policies (zero rclcpp dependency).
// Design patterns applied:
//   - Flyweight / Immutable Snapshot: SceneSnapshot (flat CSR 2-D spatial grid)
//   - Schmitt Trigger State Policy:   PivotHysteresisPolicy (enter/exit bands)
//   - Strategy Pattern:               ForwardSafetyEvaluator (hybrid arc + curve)
//   - Debounced Non-Blocking Gate:    CorridorClearanceGate
//   - Chain of Responsibility + Sliding-Window Quota: ObstructionRecoveryPolicy
//   - Exponential Backoff:            ReplanBackoffPolicy

#include <navigation/tracking.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace navigation {

struct ClearanceFailure {
  const char* cause = nullptr;
  std::array<double, 2> checked_pose{};
  std::array<double, 2> hit{};
};

// ---------------------------------------------------------------------------
// 1. Flyweight / Precomputed Spatial Index: SceneSnapshot
//    Replaces per-tick std::vector hull allocations and unordered_map lookups
//    with a contiguous CSR 2-D cell grid built once per scene packet.
// ---------------------------------------------------------------------------
class SceneSnapshot {
 public:
  static constexpr double kCellSize = 0.25;

  void clear_snapshot() {
    valid_ = false;
    hull_.clear();
    rho_ = 0.0;
    points_.clear();
    cell_offsets_.clear();
    grid_w_ = grid_h_ = 0;
    require_observed_ = false;
    obs_cells_.clear();
    obs_w_ = obs_h_ = 0;
  }

  void build(const std::vector<std::array<double, 2>>& footprint_hull,
             const std::array<double, 4>& window_bounds,
             const std::array<double, 2>& scene_center,
             double scene_radius,
             double environment_margin,
             const std::vector<std::array<double, 2>>& obstacle_xy,
             bool require_observed_space = false,
             double observed_resolution = 0.10,
             const std::vector<std::array<double, 2>>& observed_free_xy = {}) {
    clear_snapshot();
    hull_ = footprint_hull;
    rho_ = 0.0;
    for (const auto& pt : hull_) {
      rho_ = std::max(rho_, std::hypot(pt[0], pt[1]));
    }
    window_bounds_ = window_bounds;
    scene_center_ = scene_center;
    scene_radius_ = scene_radius;
    env_margin_ = environment_margin;
    require_observed_ = require_observed_space;
    obs_res_ = std::max(0.04, observed_resolution);

    // Build flat CSR 2-D grid over obstacle points within bounding box.
    if (!obstacle_xy.empty()) {
      double min_x = std::numeric_limits<double>::infinity();
      double min_y = std::numeric_limits<double>::infinity();
      double max_x = -std::numeric_limits<double>::infinity();
      double max_y = -std::numeric_limits<double>::infinity();
      for (const auto& p : obstacle_xy) {
        min_x = std::min(min_x, p[0]);
        min_y = std::min(min_y, p[1]);
        max_x = std::max(max_x, p[0]);
        max_y = std::max(max_y, p[1]);
      }
      grid_ox_ = std::floor(min_x / kCellSize) * kCellSize;
      grid_oy_ = std::floor(min_y / kCellSize) * kCellSize;
      const int max_gx = static_cast<int>(std::floor((max_x - grid_ox_) / kCellSize));
      const int max_gy = static_cast<int>(std::floor((max_y - grid_oy_) / kCellSize));
      // Guard against pathological outlier coordinates blowing up grid memory.
      if (max_gx >= 0 && max_gy >= 0 && max_gx < 4096 && max_gy < 4096) {
        grid_w_ = max_gx + 1;
        grid_h_ = max_gy + 1;
        const size_t n_cells = static_cast<size_t>(grid_w_) * static_cast<size_t>(grid_h_);
        cell_offsets_.assign(n_cells + 1, 0);
        for (const auto& p : obstacle_xy) {
          const int gx = static_cast<int>(std::floor((p[0] - grid_ox_) / kCellSize));
          const int gy = static_cast<int>(std::floor((p[1] - grid_oy_) / kCellSize));
          if (gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_) {
            ++cell_offsets_[static_cast<size_t>(gy) * grid_w_ + gx + 1];
          }
        }
        for (size_t i = 1; i <= n_cells; ++i) {
          cell_offsets_[i] += cell_offsets_[i - 1];
        }
        points_.resize(cell_offsets_[n_cells]);
        std::vector<uint32_t> write_pos = cell_offsets_;
        for (const auto& p : obstacle_xy) {
          const int gx = static_cast<int>(std::floor((p[0] - grid_ox_) / kCellSize));
          const int gy = static_cast<int>(std::floor((p[1] - grid_oy_) / kCellSize));
          if (gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_) {
            const size_t idx = static_cast<size_t>(gy) * grid_w_ + gx;
            points_[write_pos[idx]++] = p;
          }
        }
      }
    }

    // Build flat observed_free byte grid when required.
    if (require_observed_ && !observed_free_xy.empty()) {
      double min_x = std::numeric_limits<double>::infinity();
      double min_y = std::numeric_limits<double>::infinity();
      double max_x = -std::numeric_limits<double>::infinity();
      double max_y = -std::numeric_limits<double>::infinity();
      for (const auto& p : observed_free_xy) {
        min_x = std::min(min_x, p[0]);
        min_y = std::min(min_y, p[1]);
        max_x = std::max(max_x, p[0]);
        max_y = std::max(max_y, p[1]);
      }
      obs_ox_ = std::floor(min_x / obs_res_) * obs_res_;
      obs_oy_ = std::floor(min_y / obs_res_) * obs_res_;
      const int mx = static_cast<int>(std::floor((max_x - obs_ox_) / obs_res_));
      const int my = static_cast<int>(std::floor((max_y - obs_oy_) / obs_res_));
      if (mx >= 0 && my >= 0 && mx < 4096 && my < 4096) {
        obs_w_ = mx + 1;
        obs_h_ = my + 1;
        obs_cells_.assign(static_cast<size_t>(obs_w_) * static_cast<size_t>(obs_h_), 0);
        for (const auto& p : observed_free_xy) {
          const int gx = static_cast<int>(std::floor((p[0] - obs_ox_) / obs_res_));
          const int gy = static_cast<int>(std::floor((p[1] - obs_oy_) / obs_res_));
          if (gx >= 0 && gx < obs_w_ && gy >= 0 && gy < obs_h_) {
            obs_cells_[static_cast<size_t>(gy) * obs_w_ + gx] = 1;
          }
        }
      }
    }

    // Phase 4.6.4: Precompute body-frame observed-free footprint sample points ONCE
    // at build() time (center + inflated vertices + uniform interior grid). Replaces
    // the 12x12=144-cell nested polygon hits() loop per clear() call -> 30-50x faster!
    obs_sample_pts_.clear();
    if (require_observed_ && hull_.size() >= 3) {
      double hmin_x = 1e9, hmin_y = 1e9, hmax_x = -1e9, hmax_y = -1e9;
      obs_sample_pts_.push_back({0.0, 0.0});
      for (const auto& v : hull_) {
        hmin_x = std::min(hmin_x, v[0]);
        hmin_y = std::min(hmin_y, v[1]);
        hmax_x = std::max(hmax_x, v[0]);
        hmax_y = std::max(hmax_y, v[1]);
        obs_sample_pts_.push_back(v);
        const double rn = std::hypot(v[0], v[1]);
        if (rn > 1e-4 && env_margin_ > 1e-4) {
          const double sc = (rn + env_margin_) / rn;
          obs_sample_pts_.push_back({v[0] * sc, v[1] * sc});
        }
      }
      const double step = std::max(0.15, obs_res_ * 1.5);
      for (double bx = hmin_x - env_margin_; bx <= hmax_x + env_margin_ + 1e-6; bx += step) {
        for (double by = hmin_y - env_margin_; by <= hmax_y + env_margin_ + 1e-6; by += step) {
          if (navigation::hits(bx, by, hull_, env_margin_)) {
            obs_sample_pts_.push_back({bx, by});
          }
        }
      }
    }

    valid_ = !hull_.empty();
  }

  bool valid() const { return valid_; }
  double footprint_radius() const { return rho_; }
  double environment_margin() const { return env_margin_; }
  const std::vector<std::array<double, 2>>& hull() const { return hull_; }
  bool has_observed_free() const { return !obs_cells_.empty(); }
  size_t obstacle_count() const { return points_.size(); }

  struct NearbyObstacle {
    double bx = 0.0;        // obstacle x in robot body frame
    double by = 0.0;        // obstacle y in robot body frame
    double cx = 0.0;        // closest hull point x in robot body frame
    double cy = 0.0;        // closest hull point y in robot body frame
    double clearance = 0.0; // signed distance from hull edge (>0 outside, <=0 inside)
    double nx = 0.0;        // unit outward normal in body frame (hull -> obstacle)
    double ny = 0.0;
  };

  // Allocation-light O(local_cells) query returning at most 1 closest obstacle
  // per 30-deg angular sector within influence_dist_m of the robot hull.
  std::vector<NearbyObstacle> nearest_obstacles(double x, double y, double yaw,
                                                double influence_dist_m) const {
    std::vector<NearbyObstacle> out;
    if (!valid_ || hull_.size() < 3 || grid_w_ <= 0 || grid_h_ <= 0) return out;
    constexpr int kSectors = 12;
    std::array<bool, kSectors> has_sec{};
    std::array<NearbyObstacle, kSectors> best_sec{};
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double range = rho_ + env_margin_ + influence_dist_m;
    const double range_sq = range * range;
    const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
    const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
    const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
    const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
    const size_t n_edges = hull_.size();
    for (int gy = gy0; gy <= gy1; ++gy) {
      const size_t row_base = static_cast<size_t>(gy) * grid_w_;
      for (int gx = gx0; gx <= gx1; ++gx) {
        const size_t cell_idx = row_base + gx;
        const uint32_t begin = cell_offsets_[cell_idx];
        const uint32_t end = cell_offsets_[cell_idx + 1];
        for (uint32_t k = begin; k < end; ++k) {
          const auto& p = points_[k];
          const double dx = p[0] - x;
          const double dy = p[1] - y;
          if (dx * dx + dy * dy > range_sq) continue;
          const double bx = c * dx + s * dy;
          const double by = -s * dx + c * dy;
          // Signed distance from CCW convex polygon hull_ to (bx, by).
          double max_signed = -1e18;
          double min_dist_sq = 1e18;
          double best_qx = 0.0, best_qy = 0.0;
          double inside_nx = 1.0, inside_ny = 0.0;
          for (size_t i = 0; i < n_edges; ++i) {
            const auto& a = hull_[i];
            const auto& b = hull_[(i + 1) % n_edges];
            const double ex = b[0] - a[0];
            const double ey = b[1] - a[1];
            const double len_sq = ex * ex + ey * ey;
            if (len_sq < 1e-12) continue;
            const double inv_len = 1.0 / std::sqrt(len_sq);
            // Outward normal for CCW polygon is (ey, -ex) / |e|.
            const double enx = ey * inv_len;
            const double eny = -ex * inv_len;
            const double sd = (bx - a[0]) * enx + (by - a[1]) * eny;
            if (sd > max_signed) {
              max_signed = sd;
              inside_nx = enx;
              inside_ny = eny;
            }
            const double t = std::clamp(((bx - a[0]) * ex + (by - a[1]) * ey) / len_sq, 0.0, 1.0);
            const double qx = a[0] + t * ex;
            const double qy = a[1] + t * ey;
            const double dsq = (bx - qx) * (bx - qx) + (by - qy) * (by - qy);
            if (dsq < min_dist_sq) {
              min_dist_sq = dsq;
              best_qx = qx;
              best_qy = qy;
            }
          }
          NearbyObstacle obs;
          obs.bx = bx;
          obs.by = by;
          obs.cx = best_qx;
          obs.cy = best_qy;
          if (max_signed <= 0.0) {
            obs.clearance = max_signed;
            obs.nx = inside_nx;
            obs.ny = inside_ny;
          } else {
            const double dist = std::sqrt(min_dist_sq);
            if (dist > env_margin_ + influence_dist_m) continue;
            obs.clearance = dist;
            if (dist > 1e-6) {
              obs.nx = (bx - best_qx) / dist;
              obs.ny = (by - best_qy) / dist;
            } else {
              obs.nx = inside_nx;
              obs.ny = inside_ny;
            }
          }
          double ang = std::atan2(by, bx);
          if (ang < 0.0) ang += 2.0 * M_PI;
          const int sec = std::clamp(static_cast<int>(ang / (2.0 * M_PI / kSectors)), 0, kSectors - 1);
          if (!has_sec[sec] || obs.clearance < best_sec[sec].clearance) {
            has_sec[sec] = true;
            best_sec[sec] = obs;
          }
        }
      }
    }
    out.reserve(kSectors);
    for (int i = 0; i < kSectors; ++i) {
      if (has_sec[i]) out.push_back(best_sec[i]);
    }
    return out;
  }

  bool is_observed_free(double x, double y) const {
    if (obs_cells_.empty()) return false;
    const int gx = static_cast<int>(std::floor((x - obs_ox_) / obs_res_));
    const int gy = static_cast<int>(std::floor((y - obs_oy_) / obs_res_));
    if (gx < 0 || gx >= obs_w_ || gy < 0 || gy >= obs_h_) return false;
    return obs_cells_[static_cast<size_t>(gy) * obs_w_ + gx] != 0;
  }

  // Allocation-free O(local_cells) collision query.
  bool clear(double x, double y, double yaw, double extra = 0.0,
             ClearanceFailure* failure = nullptr) const {
    const auto reject = [&](const char* cause, double hit_x, double hit_y) {
      if (failure) *failure = {cause, {x, y}, {hit_x, hit_y}};
      return false;
    };
    if (!valid_) return reject("scene_missing", x, y);
    if (require_observed_ && !is_observed_free(x, y)) {
      return reject("center_unobserved", x, y);
    }

    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double margin = env_margin_ + extra;

    for (const auto& p : hull_) {
      const double wx = x + c * p[0] - s * p[1];
      const double wy = y + s * p[0] + c * p[1];
      if (wx - env_margin_ < window_bounds_[0] || wy - env_margin_ < window_bounds_[1] ||
          wx + env_margin_ > window_bounds_[2] || wy + env_margin_ > window_bounds_[3]) {
        return reject("outside_map_window", wx, wy);
      }
    }

    if (require_observed_) {
      const double sc = (extra > 1e-4 && rho_ > 1e-4) ? ((rho_ + extra) / rho_) : 1.0;
      for (const auto& sp : obs_sample_pts_) {
        const double bx = sp[0] * sc;
        const double by = sp[1] * sc;
        const double wx = x + c * bx - s * by;
        const double wy = y + s * bx + c * by;
        if (!is_observed_free(wx, wy)) {
          return reject("footprint_unobserved", wx, wy);
        }
      }
    }

    if (std::hypot(x - scene_center_[0], y - scene_center_[1]) + rho_ + margin > scene_radius_) {
      return reject("outside_scene_radius", x, y);
    }

    if (grid_w_ > 0 && grid_h_ > 0) {
      const double range = rho_ + margin;
      const double range_sq = range * range;
      const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
      const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
      const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
      const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
      for (int gy = gy0; gy <= gy1; ++gy) {
        const size_t row_base = static_cast<size_t>(gy) * grid_w_;
        for (int gx = gx0; gx <= gx1; ++gx) {
          const size_t cell_idx = row_base + gx;
          const uint32_t begin = cell_offsets_[cell_idx];
          const uint32_t end = cell_offsets_[cell_idx + 1];
          for (uint32_t k = begin; k < end; ++k) {
            const auto& p = points_[k];
            const double dx = p[0] - x;
            const double dy = p[1] - y;
            if (dx * dx + dy * dy > range_sq) continue;
            if (navigation::hits(c * dx + s * dy, -s * dx + c * dy, hull_, margin)) {
              // Distinguish a real body hit from a point that is only inside
              // the safety-margin band. The latter may be escaped if it is at
              // the current start pose; it must not silently authorize a full
              // path through the buffer.
              const bool physical = navigation::hits(c * dx + s * dy, -s * dx + c * dy, hull_, 0.0);
              return reject(physical ? "obstacle_point" : "obstacle_point_in_margin", p[0], p[1]);
            }
          }
        }
      }
    }
    return true;
  }

  // Exact signed clearance (meters) from the physical hull_ (extra = 0) at (x, y, yaw)
  // to the nearest obstacle within env_margin_ + search_extra_m.
  //   < 0 : obstacle point penetrates inside hull_
  //   = 0 : on hull_ boundary
  //   > 0 : outside hull_ (< env_margin_ means inside safety margin band)
  // Returns -1.0 if scene invalid, outside bounds/radius, or unobserved when required.
  double min_signed_clearance(double x, double y, double yaw,
                              double search_extra_m = 0.25) const {
    if (!valid_ || hull_.size() < 3) return -1.0;
    if (require_observed_ && !is_observed_free(x, y)) return -1.0;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double margin = env_margin_;
    for (const auto& p : hull_) {
      const double wx = x + c * p[0] - s * p[1];
      const double wy = y + s * p[0] + c * p[1];
      if (wx - margin < window_bounds_[0] || wy - margin < window_bounds_[1] ||
          wx + margin > window_bounds_[2] || wy + margin > window_bounds_[3]) {
        return -1.0;
      }
    }
    if (require_observed_) {
      for (const auto& sp : obs_sample_pts_) {
        const double wx = x + c * sp[0] - s * sp[1];
        const double wy = y + s * sp[0] + c * sp[1];
        if (!is_observed_free(wx, wy)) {
          return -1.0;
        }
      }
    }
    if (std::hypot(x - scene_center_[0], y - scene_center_[1]) + rho_ + margin > scene_radius_) {
      return -1.0;
    }
    const double max_clear = env_margin_ + std::max(0.05, search_extra_m);
    double best_clear = max_clear;
    if (grid_w_ > 0 && grid_h_ > 0) {
      const double range = rho_ + max_clear;
      const double range_sq = range * range;
      const size_t n_edges = hull_.size();
      const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
      const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
      const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
      const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
      for (int gy = gy0; gy <= gy1; ++gy) {
        const size_t row_base = static_cast<size_t>(gy) * grid_w_;
        for (int gx = gx0; gx <= gx1; ++gx) {
          const size_t cell_idx = row_base + gx;
          const uint32_t begin = cell_offsets_[cell_idx];
          const uint32_t end = cell_offsets_[cell_idx + 1];
          for (uint32_t k = begin; k < end; ++k) {
            const auto& p = points_[k];
            const double dx = p[0] - x;
            const double dy = p[1] - y;
            if (dx * dx + dy * dy > range_sq) continue;
            const double bx = c * dx + s * dy;
            const double by = -s * dx + c * dy;
            double max_signed = -1e18;
            double min_dist_sq = 1e18;
            for (size_t i = 0; i < n_edges; ++i) {
              const auto& a = hull_[i];
              const auto& b = hull_[(i + 1) % n_edges];
              const double ex = b[0] - a[0];
              const double ey = b[1] - a[1];
              const double len_sq = ex * ex + ey * ey;
              if (len_sq < 1e-12) continue;
              const double inv_len = 1.0 / std::sqrt(len_sq);
              const double sd = (bx - a[0]) * (ey * inv_len) + (by - a[1]) * (-ex * inv_len);
              if (sd > max_signed) max_signed = sd;
              const double t = std::clamp(((bx - a[0]) * ex + (by - a[1]) * ey) / len_sq, 0.0, 1.0);
              const double qx = a[0] + t * ex;
              const double qy = a[1] + t * ey;
              const double dsq = (bx - qx) * (bx - qx) + (by - qy) * (by - qy);
              if (dsq < min_dist_sq) min_dist_sq = dsq;
            }
            const double signed_d = (max_signed <= 0.0) ? max_signed : std::sqrt(min_dist_sq);
            if (signed_d < best_clear) best_clear = signed_d;
          }
        }
      }
    }
    return best_clear;
  }

  // Safe reverse-escape query: strictly enforces full-footprint collision checking
  // against ALL rear/side obstacles (body_x <= front_exempt_x) and against ALL
  // obstacles once backed away > front_exempt_dist_m, while not letting a human
  // already standing in front of the nose (body_x > front_exempt_x) veto backing
  // strictly AWAY from them.
  bool clear_for_reverse(double x, double y, double yaw, double backed_m,
                         double extra = 0.01,
                         ClearanceFailure* failure = nullptr) const {
    const auto reject = [&](const char* cause, double hit_x, double hit_y) {
      if (failure) *failure = {cause, {x, y}, {hit_x, hit_y}};
      return false;
    };
    if (!valid_) return reject("scene_missing", x, y);

    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double margin = env_margin_ + extra;

    for (const auto& p : hull_) {
      const double wx = x + c * p[0] - s * p[1];
      const double wy = y + s * p[0] + c * p[1];
      if (wx - env_margin_ < window_bounds_[0] || wy - env_margin_ < window_bounds_[1] ||
          wx + env_margin_ > window_bounds_[2] || wy + env_margin_ > window_bounds_[3]) {
        return reject("outside_map_window", wx, wy);
      }
    }

    if (std::hypot(x - scene_center_[0], y - scene_center_[1]) + rho_ + margin > scene_radius_) {
      return reject("outside_scene_radius", x, y);
    }

    if (grid_w_ > 0 && grid_h_ > 0) {
      const double range = rho_ + margin;
      const double range_sq = range * range;
      const bool allow_front_pullaway = (backed_m <= 0.25);
      constexpr double kFrontExemptBodyX = 0.20;
      const int gx0 = std::max(0, static_cast<int>(std::floor((x - range - grid_ox_) / kCellSize)));
      const int gx1 = std::min(grid_w_ - 1, static_cast<int>(std::floor((x + range - grid_ox_) / kCellSize)));
      const int gy0 = std::max(0, static_cast<int>(std::floor((y - range - grid_oy_) / kCellSize)));
      const int gy1 = std::min(grid_h_ - 1, static_cast<int>(std::floor((y + range - grid_oy_) / kCellSize)));
      for (int gy = gy0; gy <= gy1; ++gy) {
        const size_t row_base = static_cast<size_t>(gy) * grid_w_;
        for (int gx = gx0; gx <= gx1; ++gx) {
          const size_t cell_idx = row_base + gx;
          const uint32_t begin = cell_offsets_[cell_idx];
          const uint32_t end = cell_offsets_[cell_idx + 1];
          for (uint32_t k = begin; k < end; ++k) {
            const auto& p = points_[k];
            const double dx = p[0] - x;
            const double dy = p[1] - y;
            if (dx * dx + dy * dy > range_sq) continue;
            const double bx = c * dx + s * dy;
            const double by = -s * dx + c * dy;
            if (allow_front_pullaway && bx > kFrontExemptBodyX) continue;
            if (navigation::hits(bx, by, hull_, margin)) {
              return reject("obstacle_point", p[0], p[1]);
            }
          }
        }
      }
    }
    return true;
  }

 private:
  bool valid_ = false;
  std::vector<std::array<double, 2>> hull_;
  double rho_ = 0.0;
  std::array<double, 4> window_bounds_{};
  std::array<double, 2> scene_center_{};
  double scene_radius_ = 0.0;
  double env_margin_ = 0.0;

  double grid_ox_ = 0.0, grid_oy_ = 0.0;
  int grid_w_ = 0, grid_h_ = 0;
  std::vector<uint32_t> cell_offsets_;
  std::vector<std::array<double, 2>> points_;

  bool require_observed_ = false;
  double obs_res_ = 0.10, obs_ox_ = 0.0, obs_oy_ = 0.0;
  int obs_w_ = 0, obs_h_ = 0;
  std::vector<uint8_t> obs_cells_;
  std::vector<std::array<double, 2>> obs_sample_pts_;
};

// ---------------------------------------------------------------------------
// 2. Schmitt Trigger State Policy: PivotHysteresisPolicy
//    Prevents ALIGN/ROTATING <-> MOVING chattering across the enter threshold:
//    once pivoting begins, it stays locked until |yaw_error| <= exit_tol.
// ---------------------------------------------------------------------------
struct PivotHysteresisPolicy {
  double enter_yaw_rad = 1.15;          // ~66 deg: 4WS turns <66 deg smoothly in Ackermann arc
  double start_align_progress_m = 0.20;

  bool should_pivot(bool currently_pivoting,
                    bool can_pivot,
                    bool at_goal,
                    bool near_goal,
                    bool goal_yaw_align,
                    bool approach_pivot,
                    bool start_aligned,
                    double progress_s,
                    double yaw_error,
                    double align_tol,
                    double projected_forward_v,
                    double spin_v_threshold) const {
    if (!can_pivot) return false;
    if (goal_yaw_align || approach_pivot) return true;
    if (at_goal || near_goal) return false;

    const double abs_err = std::abs(yaw_error);
    // Schmitt trigger latch: once in ALIGN/ROTATING, finish turning down to align_tol!
    if (currently_pivoting && abs_err > align_tol) {
      return true;
    }
    const bool start_align = !start_aligned && progress_s < start_align_progress_m && abs_err > align_tol;
    // Never force an X-shape in-place pivot on small/medium bypass turns (<= 60 deg)
    // just because admitted_speed briefly dipped; 4WS Ackermann + FourWsSmoothFilter
    // smoothly drives < 60 deg arcs while keeping v >= min_start_v > spin_v_threshold.
    const bool below_spin =
        (projected_forward_v <= spin_v_threshold + 0.001) && (abs_err > std::max(align_tol, 1.05));
    return abs_err > enter_yaw_rad || start_align || below_spin;
  }
};

// ---------------------------------------------------------------------------
// 3. Strategy Pattern: ForwardSafetyEvaluator
//    Hybrid immediate feedback arc (0..arc_window_s) + planned curve following
//    for the remaining braking horizon so tight S-curves & doorways do not
//    false-alarm by shooting an open-loop constant-w arc into corridor walls.
// ---------------------------------------------------------------------------
struct ForwardSafetyConfig {
  // Low-speed creep must be checked at its actual speed. A fixed 0.22 m/s
  // lookahead made a 0.01 m/s turn look like a high-speed collision and caused
  // stop/GO near corners. The braking horizon still uses reaction_s below.
  double min_check_v_mps = 0.05;
  double reaction_s = 0.60;
  double arc_window_s = 0.30;
  double max_horizon_s = 1.60;
  double step_s = 0.04;
  double clearance_extra_m = 0.0;
  double arc_decay_tau_s = 0.35;
};

struct ForwardSafetyEvaluator {
  ForwardSafetyConfig cfg{};

  bool check_motion(const SceneSnapshot& scene,
                    const Curve* curve,
                    double progress_s,
                    double x, double y, double yaw,
                    double cmd_v, double cmd_w,
                    double decel,
                    ClearanceFailure* out_failure = nullptr,
                    double* out_check_v = nullptr) const {
    const double check_v = std::max(cmd_v, cfg.min_check_v_mps);
    if (out_check_v) *out_check_v = check_v;
    // Preserve the exact physical path curvature kappa = cmd_w / cmd_v when check_v > cmd_v!
    // Otherwise inflating check_v to 0.25 m/s while keeping low-speed cmd_w flattens the
    // simulated turn radius by 2..3x and falsely rejects valid low-speed 4WS escape arcs.
    const double check_w = (cmd_v > 0.01) ? (cmd_w * (check_v / cmd_v)) : cmd_w;
    const double safe_decel = std::max(0.05, decel);
    const double horizon = std::min(cfg.max_horizon_s, cfg.reaction_s + check_v / safe_decel);

    double px = x, py = y, a = yaw;
    double arc_end_s = progress_s;
    double curve_dx = 0.0, curve_dy = 0.0;
    bool curve_attached = false;

    // Phase 4.6.2 + 4.6.3 Directional Monotonic Escape & Rear-Side Pass-Through:
    // 1) Front/corner close intrusion (c0 >= -0.045): allow ONLY escape arcs whose signed
    //    clearance strictly increases on every step (dh/ds >= 0.035) and exits margin <= 0.34 m.
    // 2) Rear-half side margin pass-through (hit strictly behind center body_x <= -0.05 and
    //    outside physical hull c0 >= 0.0): allow continuing forward without turning into them
    //    (cur_c >= prev_c - 0.0005 && cur_c >= 0.0) until rear bumper clears within <= 0.48 m!
    ClearanceFailure initial_fail;
    bool in_close_escape = false;
    bool rear_side_passthrough = false;
    double prev_escape_c = 0.0;
    double start_c0_val = 0.0;
    if (!scene.clear(x, y, yaw, cfg.clearance_extra_m, &initial_fail)) {
      const std::string cause_str = (initial_fail.cause != nullptr) ? initial_fail.cause : "";
      const double c0 = scene.min_signed_clearance(x, y, yaw);
      if ((cause_str == "obstacle_point_in_margin" || cause_str == "obstacle_point") && c0 >= -0.045) {
        in_close_escape = true;
        prev_escape_c = c0;
        start_c0_val = c0;
        if (cause_str == "obstacle_point_in_margin" && c0 >= 0.0) {
          const double hdx = initial_fail.hit[0] - x;
          const double hdy = initial_fail.hit[1] - y;
          const double hit_bx = std::cos(yaw) * hdx + std::sin(yaw) * hdy;
          if (hit_bx <= -0.05) {
            rear_side_passthrough = true;
          }
        }
      } else {
        if (out_failure) *out_failure = initial_fail;
        return false;
      }
    }
    const bool start_was_close = in_close_escape;

    double escaped_travel_m = 0.0;
    const double req_step_dc = std::max(1e-4, 0.035 * check_v * cfg.step_s);
    for (double t = 0.0; t <= horizon + 1e-9; t += cfg.step_s) {
      if (t > 1e-9) {
        if (!scene.clear(px, py, a, cfg.clearance_extra_m, out_failure)) {
          const double max_esc_m = rear_side_passthrough ? 0.48 : 0.34;
          if (in_close_escape && escaped_travel_m <= max_esc_m) {
            const double cur_c = scene.min_signed_clearance(px, py, a);
            const bool step_ok = rear_side_passthrough
                                     ? (cur_c >= prev_escape_c - 0.0005 && cur_c >= 0.0)
                                     : (cur_c >= prev_escape_c + req_step_dc && cur_c >= -0.045);
            if (step_ok) {
              prev_escape_c = std::max(prev_escape_c, cur_c);
            } else {
              if (out_failure) *out_failure = initial_fail;
              return false;
            }
          } else {
            if (in_close_escape && out_failure) *out_failure = initial_fail;
            return false;
          }
        } else {
          in_close_escape = false;
        }
      }
      // Hold the escape curvature over a full 0.30 m spatial peel-out (not 0.30 s,
      // which at v = 0.12 m/s is only 3.6 cm!) before decaying yaw rate.
      const double eff_arc_win = start_was_close
                                     ? (0.30 / std::max(0.05, check_v))
                                     : cfg.arc_window_s;
      const double eff_decay_tau = start_was_close ? (0.14 / std::max(0.05, check_v)) : cfg.arc_decay_tau_s;
      if (t < eff_arc_win || curve == nullptr) {
        const double w_t = (t <= eff_arc_win)
                               ? check_w
                               : check_w * std::exp(-(t - eff_arc_win) / eff_decay_tau);
        a += w_t * cfg.step_s;
        px += check_v * std::cos(a) * cfg.step_s;
        py += check_v * std::sin(a) * cfg.step_s;
        escaped_travel_m += check_v * cfg.step_s;
      } else {
        if (!curve_attached) {
          arc_end_s = curve->nearest(px, py);
          const auto anchor = curve->at(arc_end_s);
          curve_dx = px - anchor.x;
          curve_dy = py - anchor.y;
          curve_attached = true;
        }
        const double ds = check_v * (t - cfg.arc_window_s + cfg.step_s);
        const double target_s = std::min(curve->length, arc_end_s + ds);
        const auto sample = curve->at(target_s);
        // Smoothly decay lateral offset onto the planned B-spline.
        const double blend = std::exp(-(t - cfg.arc_window_s) / 0.40);
        const double nx = sample.x + curve_dx * blend;
        const double ny = sample.y + curve_dy * blend;
        escaped_travel_m += std::hypot(nx - px, ny - py);
        px = nx;
        py = ny;
        a = sample.yaw;
        if (target_s >= curve->length - 1e-4) break;
      }
    }
    const bool end_ok =
        !in_close_escape ||
        (rear_side_passthrough && escaped_travel_m < 0.45) ||
        (!rear_side_passthrough && escaped_travel_m < 0.24 && prev_escape_c >= start_c0_val + 0.015);
    if (!end_ok) {
      if (out_failure) *out_failure = initial_fail;
      return false;
    }
    return true;
  }
};

// ---------------------------------------------------------------------------
// 4. Debounced Non-Blocking Gate: CorridorClearanceGate
//    - Absorbs 1-frame lidar noise via debounce_frames (2 frames)
//    - Never silences replanning or reverse recovery!
//    - Resumes cleanly after confirm_frames distinct fresh scans >= settle_s.
// ---------------------------------------------------------------------------
class CorridorClearanceGate {
 public:
  int debounce_frames = 2;
  int confirm_frames = 2;
  double settle_s = 0.50;

  void reset() {
    consecutive_blocks_ = 0;
    blocked_ = false;
    clear_frames_ = 0;
    clear_since_s_ = 0.0;
    first_scene_ns_ = 0;
    first_scan_ns_ = 0;
    last_scene_ns_ = 0;
    last_scan_ns_ = 0;
  }

  void reset_clear_progress(int64_t scene_ns, int64_t scan_ns) {
    clear_frames_ = 0;
    last_scene_ns_ = scene_ns;
    last_scan_ns_ = scan_ns;
  }

  // Returns true if the blockage is confirmed (debounced) and motion must stop.
  bool on_blocked_tick(int64_t scene_ns, int64_t scan_ns) {
    ++consecutive_blocks_;
    clear_frames_ = 0;
    last_scene_ns_ = scene_ns;
    last_scan_ns_ = scan_ns;
    if (consecutive_blocks_ >= debounce_frames) {
      blocked_ = true;
    }
    return blocked_;
  }

  void on_clear_tick_when_unblocked() {
    consecutive_blocks_ = 0;
  }

  bool is_blocked() const { return blocked_; }
  int consecutive_blocks() const { return consecutive_blocks_; }

  // Called while blocked when a candidate forward/turn motion passes safety.
  // Returns true once distinct fresh scans confirm the corridor is clear.
  bool confirm_clear(bool rotation_observed, bool scan_fresh,
                     int64_t scene_ns, int64_t scan_ns, double now_s) {
    if (!blocked_) return true;
    if (!rotation_observed || !scan_fresh) {
      clear_frames_ = 0;
      last_scene_ns_ = scene_ns;
      last_scan_ns_ = scan_ns;
      return false;
    }
    if (scene_ns > last_scene_ns_ && scan_ns > last_scan_ns_) {
      if (clear_frames_ == 0) {
        clear_since_s_ = now_s;
        first_scene_ns_ = scene_ns;
        first_scan_ns_ = scan_ns;
      }
      ++clear_frames_;
      last_scene_ns_ = scene_ns;
      last_scan_ns_ = scan_ns;
    }
    const int64_t settle_ns = static_cast<int64_t>(settle_s * 1e9);
    const bool span_ok = (last_scene_ns_ - first_scene_ns_ >= settle_ns) &&
                         (last_scan_ns_ - first_scan_ns_ >= settle_ns);
    if (clear_frames_ >= confirm_frames && (now_s - clear_since_s_ >= settle_s) && span_ok) {
      reset();
      return true;
    }
    return false;
  }

 private:
  int consecutive_blocks_ = 0;
  bool blocked_ = false;
  int clear_frames_ = 0;
  double clear_since_s_ = 0.0;
  int64_t first_scene_ns_ = 0, first_scan_ns_ = 0;
  int64_t last_scene_ns_ = 0, last_scan_ns_ = 0;
};

// ---------------------------------------------------------------------------
// 5. Chain of Responsibility + Sliding-Window Quota: ObstructionRecoveryPolicy
//    Handles continuous close-range human blocking cleanly:
//      L1 Dynamic Yield (1.8 s / 8.0 s corridor) -> L2 Detour Replan ->
//      L3 Bounded Reverse (with sliding-window quota replenishment!) -> L4 Safe Standby.
// ---------------------------------------------------------------------------
enum class RecoveryDecision {
  kNone,
  kYieldWait,
  kStartReverse,
  kRearLookScan,
  kSafeHoldWait,
};

class ObstructionRecoveryPolicy {
 public:
  double yield_wait_s = 1.5;
  double corridor_yield_wait_s = 1.5;
  double close_intrusion_yield_wait_s = 1.5;
  double retry_cooldown_s = 2.0;
  double rear_look_cooldown_s = 30.0;
  double rear_look_fail_cooldown_s = 8.0;
  double quota_window_s = 25.0;
  double progress_reset_m = 1.50;
  int max_attempts_per_window = 3;
  int session_max_attempts = 8;

  void reset() {
    window_attempts_.clear();
    total_attempts_ = 0;
    blocked_since_s_ = 0.0;
    cooldown_until_s_ = 0.0;
    rear_look_cooldown_until_s_ = 0.0;
    has_anchor_ = false;
  }

  void note_moving_clear() {
    blocked_since_s_ = 0.0;
  }

  void update_forward_progress(double x, double y) {
    if (!has_anchor_) return;
    const double along = (x - anchor_x_) * std::cos(anchor_yaw_) +
                         (y - anchor_y_) * std::sin(anchor_yaw_);
    if (along >= progress_reset_m) {
      // Genuine forward escape into a new corridor: reset both window and session counters
      // so long multi-pedestrian runs never permanently exhaust reverse recovery.
      window_attempts_.clear();
      total_attempts_ = 0;
      rear_look_cooldown_until_s_ = 0.0;
      has_anchor_ = false;
    }
  }

  int recent_attempts(double now_s) {
    prune(now_s);
    return static_cast<int>(window_attempts_.size());
  }

  int total_attempts() const { return total_attempts_; }

  bool can_reverse(double now_s) {
    prune(now_s);
    return now_s >= cooldown_until_s_ &&
           static_cast<int>(window_attempts_.size()) < max_attempts_per_window &&
           total_attempts_ < session_max_attempts;
  }

  bool can_rear_look(double now_s) const {
    return now_s >= rear_look_cooldown_until_s_;
  }

  void record_reverse_started(double x, double y, double yaw, double now_s) {
    if (!has_anchor_) {
      anchor_x_ = x;
      anchor_y_ = y;
      anchor_yaw_ = yaw;
      has_anchor_ = true;
    }
    prune(now_s);
    window_attempts_.push_back(now_s);
    ++total_attempts_;
    blocked_since_s_ = 0.0;
  }

  void record_reverse_finished(double travelled_m, double min_travel_m, double now_s) {
    // Do not burn a reverse quota slot if aborted at < 2 cm (zero movement).
    if (travelled_m < 0.02 && !window_attempts_.empty()) {
      window_attempts_.pop_back();
      if (total_attempts_ > 0) --total_attempts_;
      cooldown_until_s_ = now_s + std::min(retry_cooldown_s, 1.5);
    } else if (travelled_m < min_travel_m) {
      cooldown_until_s_ = now_s + retry_cooldown_s;
    } else {
      cooldown_until_s_ = now_s + 0.8;
    }
  }

  void record_rear_look_started(double now_s) {
    blocked_since_s_ = 0.0;
    rear_look_cooldown_until_s_ = now_s + rear_look_cooldown_s;
  }

  void record_rear_look_completed(double now_s, bool success) {
    blocked_since_s_ = 0.0;
    if (success) {
      // Rear environment has just been visually confirmed by forward LiDAR:
      // refresh the reverse quota so the robot can safely back up or detour.
      window_attempts_.clear();
      if (total_attempts_ >= session_max_attempts) {
        total_attempts_ = std::max(0, session_max_attempts - 1);
      }
      cooldown_until_s_ = now_s + 0.3;
      rear_look_cooldown_until_s_ = now_s + rear_look_cooldown_s;
    } else {
      rear_look_cooldown_until_s_ = now_s + rear_look_fail_cooldown_s;
    }
  }

  RecoveryDecision evaluate(bool blocked, bool reverse_enabled,
                            bool rear_potentially_clear, double now_s,
                            bool corridor_blocked = false,
                            bool close_front_intrusion = false,
                            bool can_pivot_for_rear_look = true) {
    if (!blocked) {
      blocked_since_s_ = 0.0;
      return RecoveryDecision::kNone;
    }
    if (blocked_since_s_ <= 0.0) {
      blocked_since_s_ = now_s;
    }
    const double wait_s = close_front_intrusion
                              ? close_intrusion_yield_wait_s
                              : (corridor_blocked ? corridor_yield_wait_s : yield_wait_s);
    if (now_s - blocked_since_s_ < wait_s) {
      return RecoveryDecision::kYieldWait;
    }
    if (reverse_enabled && rear_potentially_clear && can_reverse(now_s)) {
      return RecoveryDecision::kStartReverse;
    }
    // If reverse quota is exhausted OR rear space is unobserved, instead of passively
    // waiting forever, rotate in place to scan the rear with the forward LiDAR and
    // refresh the map + reverse budget.
    // Rotate in place to look behind ONLY when the rear is genuinely unobserved.
    // A merely exhausted reverse quota (rear already known clear) must not trigger a
    // ~20 s 180-deg look-and-return; wait for the sliding window to refill instead.
    if (reverse_enabled && can_pivot_for_rear_look && can_rear_look(now_s) && !rear_potentially_clear) {
      return RecoveryDecision::kRearLookScan;
    }
    return RecoveryDecision::kSafeHoldWait;
  }

 private:
  void prune(double now_s) {
    while (!window_attempts_.empty() && now_s - window_attempts_.front() > quota_window_s) {
      window_attempts_.pop_front();
    }
  }

  std::deque<double> window_attempts_;
  int total_attempts_ = 0;
  double blocked_since_s_ = 0.0;
  double cooldown_until_s_ = 0.0;
  double rear_look_cooldown_until_s_ = 0.0;
  bool has_anchor_ = false;
  double anchor_x_ = 0.0, anchor_y_ = 0.0, anchor_yaw_ = 0.0;
};

// ---------------------------------------------------------------------------
// 6. Exponential Backoff: ReplanBackoffPolicy
//    Stops scan_planner_node from burning 77% CPU spinning on repeated
//    a_star_init_zero_paths at the exact same blocked robot pose.
// ---------------------------------------------------------------------------
class ReplanBackoffPolicy {
 public:
  double base_delay_s = 0.25;
  double max_delay_s = 1.00;
  double pose_move_reset_m = 0.12;
  double target_move_reset_m = 0.12;

  void reset() {
    consecutive_fails_ = 0;
    last_attempt_s_ = 0.0;
    has_pose_ = false;
  }

  bool should_skip(double x, double y, double gx, double gy, double now_s) {
    if (consecutive_fails_ <= 0) return false;
    if (has_pose_) {
      if (std::hypot(x - last_x_, y - last_y_) >= pose_move_reset_m ||
          std::hypot(gx - last_gx_, gy - last_gy_) >= target_move_reset_m) {
        reset();
        return false;
      }
    }
    const double delay = std::min(max_delay_s, base_delay_s * std::pow(2.0, std::min(consecutive_fails_ - 1, 3)));
    return (now_s - last_attempt_s_) < delay;
  }

  void record_failure(double x, double y, double gx, double gy, double now_s) {
    if (has_pose_ &&
        (std::hypot(x - last_x_, y - last_y_) >= pose_move_reset_m ||
         std::hypot(gx - last_gx_, gy - last_gy_) >= target_move_reset_m)) {
      consecutive_fails_ = 0;
    }
    ++consecutive_fails_;
    last_x_ = x;
    last_y_ = y;
    last_gx_ = gx;
    last_gy_ = gy;
    last_attempt_s_ = now_s;
    has_pose_ = true;
  }

  void record_success() { reset(); }
  int consecutive_failures() const { return consecutive_fails_; }

 private:
  int consecutive_fails_ = 0;
  double last_attempt_s_ = 0.0;
  bool has_pose_ = false;
  double last_x_ = 0.0, last_y_ = 0.0, last_gx_ = 0.0, last_gy_ = 0.0;
};

// ---------------------------------------------------------------------------
// 7. Universal 4WS Curvature & Anti-Scrub Output Filter: FourWsSmoothFilter
//    Guarantees smooth, continuous wheel angles across ALL routes & states
//    (straights, S-curves, replan switches, FINAL_APPROACH, REVERSING):
//      - Seeds curvature from actual physical 4WS wheel angles on resume
//      - Low-pass + curvature-rate clamp (|dkappa/dt| <= max_dkappa_dt)
//      - Zero-crossing micro-deadzone to prevent left<->right wheel chatter
//      - Pre-alignment anti-scrub speed taper when wheels lag target > 22 deg
// ---------------------------------------------------------------------------
struct FourWsSmoothConfig {
  double wheel_base_x_m = 0.56;
  double max_curvature = 2.22;            // ~0.45 m min Ackermann turn radius
  double kappa_lpf_tau_s = 0.22;          // smooth curvature time constant
  double max_dkappa_dt = 0.80;            // max curvature rate (m^-1/s -> ~13 deg/s wheel steer)
  double zero_deadzone_kappa = 0.04;      // < 0.7 deg wheel angle snaps cleanly to 0
  double prealign_taper_rad = 0.24;       // ~14 deg: start tapering forward speed
  double prealign_crawl_rad = 0.38;       // ~22 deg: hold crawl speed until wheels align
};

class FourWsSmoothFilter {
 public:
  FourWsSmoothConfig cfg{};

  void reset(double initial_kappa = 0.0) {
    kappa_ = std::clamp(initial_kappa, -cfg.max_curvature, cfg.max_curvature);
    initialized_ = true;
  }

  void invalidate() { initialized_ = false; }

  // Estimate current physical Ackermann curvature from measured 4WS steer angles
  // (fl, fr, rl, rr). Returns 0 if wheels are currently in X-shape pivot pose.
  static double measured_wheel_kappa(const std::array<double, 4>& q, double wheel_base_x_m) {
    if (wheel_base_x_m <= 1e-3) return 0.0;
    // Detect X-shape in-place pivot (fl and fr strongly opposite signs).
    if (q[0] * q[1] < -0.08 && std::abs(q[0]) > 0.35 && std::abs(q[1]) > 0.35) {
      return 0.0;
    }
    const double df = std::clamp(0.5 * (q[0] + q[1]), -1.25, 1.25);
    const double dr = std::clamp(0.5 * (q[2] + q[3]), -1.25, 1.25);
    return std::clamp((std::tan(df) - std::tan(dr)) / wheel_base_x_m, -2.22, 2.22);
  }

  // Smoothly shape (v, w) for ANY translating state (MOVING / FINAL_APPROACH / REVERSING).
  // Preserves emergency stops (v == 0) immediately and never violates spin threshold.
  void filter_translating(double& v, double& w, double dt,
                          const std::array<double, 4>& measured_q,
                          double min_start_v, double wmax) {
    if (std::abs(v) < 1e-6) {
      w = 0.0;
      return;
    }
    if (!initialized_) {
      kappa_ = std::clamp(measured_wheel_kappa(measured_q, cfg.wheel_base_x_m),
                          -cfg.max_curvature, cfg.max_curvature);
      initialized_ = true;
    }
    const double safe_dt = std::clamp(dt, 0.005, 0.10);
    double target_kappa = std::clamp(w / v, -cfg.max_curvature, cfg.max_curvature);
    if (std::abs(target_kappa) < cfg.zero_deadzone_kappa) {
      target_kappa = 0.0;
    }
    const double alpha = safe_dt / (cfg.kappa_lpf_tau_s + safe_dt);
    const double lpf = kappa_ + alpha * (target_kappa - kappa_);
    kappa_ = std::clamp(lpf,
                        kappa_ - cfg.max_dkappa_dt * safe_dt,
                        kappa_ + cfg.max_dkappa_dt * safe_dt);
    if (std::abs(kappa_) < 0.015 && target_kappa == 0.0) {
      kappa_ = 0.0;
    }
    // Ensure |v| never dips below min_start_v while w != 0 (prevents accidental X-pivot snap).
    if (std::abs(v) < min_start_v) {
      v = (v >= 0.0 ? min_start_v : -min_start_v);
    }
    w = v * kappa_;
    if (wmax > 1e-3 && std::abs(w) > wmax) {
      const double scale = wmax / std::abs(w);
      v *= scale;
      if (std::abs(v) < min_start_v) {
        v = (v >= 0.0 ? min_start_v : -min_start_v);
      }
      w = navigation::limit(w, wmax);
    }
  }

  // Anti-scrub pre-alignment taper: scales |v| down while preserving exact curvature (w/v)
  // whenever any wheel's target angle lags its real measured angle by > prealign_taper_rad.
  bool apply_prealign_taper(double& v, double& w, double max_steer_err_rad,
                            double min_start_v) const {
    const double abs_v = std::abs(v);
    if (abs_v <= min_start_v + 1e-6) return max_steer_err_rad > cfg.prealign_taper_rad;
    if (max_steer_err_rad > cfg.prealign_crawl_rad) {
      const double ratio = min_start_v / abs_v;
      v = (v >= 0.0 ? min_start_v : -min_start_v);
      w *= ratio;
      return true;
    }
    if (max_steer_err_rad > cfg.prealign_taper_rad) {
      const double frac = (max_steer_err_rad - cfg.prealign_taper_rad) /
                          std::max(1e-3, cfg.prealign_crawl_rad - cfg.prealign_taper_rad);
      const double scale = 1.0 - 0.78 * std::clamp(frac, 0.0, 1.0);
      const double v_mag = std::max(min_start_v, abs_v * scale);
      const double ratio = v_mag / abs_v;
      v = (v >= 0.0 ? v_mag : -v_mag);
      w *= ratio;
      return true;
    }
    return false;
  }

  void sync_actual(double v, double w) {
    if (std::abs(v) > 0.015) {
      kappa_ = std::clamp(w / v, -cfg.max_curvature, cfg.max_curvature);
      initialized_ = true;
    }
  }

  double kappa() const { return kappa_; }

 private:
  double kappa_ = 0.0;
  bool initialized_ = false;
};

struct DynamicObstacleTrack {
  double x = 0.0;        // centroid x in map frame (m)
  double y = 0.0;        // centroid y in map frame (m)
  double vx = 0.0;       // velocity x in map frame (m/s)
  double vy = 0.0;       // velocity y in map frame (m/s)
  double radius = 0.25;  // half-extent radius (m)
};

// Evaluate clearance between robot hull at (x, y, yaw) and moving tracks predicted to future time t_s.
// Returns false if any predicted moving obstacle intersects hull + env_margin + r_eff; also outputs
// the minimum extra separation (> 0 when clear) for smooth social-passing scoring.
inline bool dynamic_tracks_clear_at(const SceneSnapshot& scene,
                                    double x, double y, double yaw, double t_s,
                                    const std::vector<DynamicObstacleTrack>& tracks,
                                    double* min_extra_sep_out = nullptr) {
  if (tracks.empty() || !scene.valid()) {
    if (min_extra_sep_out) *min_extra_sep_out = 1e9;
    return true;
  }
  const double tc = std::clamp(t_s, 0.0, 3.0);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const auto& hull = scene.hull();
  const double env_m = scene.environment_margin();
  const double rho = scene.footprint_radius();
  double min_sep = 1e9;
  for (const auto& tr : tracks) {
    const double ox = tr.x + tr.vx * tc;
    const double oy = tr.y + tr.vy * tc;
    const double dx = ox - x;
    const double dy = oy - y;
    const double r_eff = std::clamp(tr.radius, 0.14, 0.70) + 0.06 * tc;
    const double dist_center = std::hypot(dx, dy);
    if (dist_center > rho + env_m + r_eff + 0.80) continue;
    const double bx = c * dx + s * dy;
    const double by = -s * dx + c * dy;
    if (navigation::hits(bx, by, hull, env_m + r_eff)) {
      if (min_extra_sep_out) *min_extra_sep_out = 0.0;
      return false;
    }
    const double approx_sep = std::max(0.0, dist_center - (rho + env_m + r_eff));
    min_sep = std::min(min_sep, approx_sep);
  }
  if (min_extra_sep_out) *min_extra_sep_out = min_sep;
  return true;
}

struct PlanarCbfConfig {
  double influence_dist_m = 0.45;   // Only obstacles within env_margin + 0.45 m engage CBF
  double extra_safe_m = 0.0;        // Share exact env_margin SSOT with planner & ForwardSafetyEvaluator
  double gamma = 1.6;               // Class-K decay rate: h_dot + gamma * h >= 0
  double weight_v = 1.0;            // QP weight on (v - v_ref)^2
  double weight_w = 0.65;           // QP weight on (w - w_ref)^2 (slightly prefers gentle steer)
  int iterations = 12;              // Weighted alternating half-space projections
};

struct PlanarCbfResult {
  double v = 0.0;
  double w = 0.0;
  bool active = false;
  double min_clearance_m = 1e9;
};

// 50 Hz 2D rigid-body Control Barrier Function (CBF) safety filter for (v, w).
// Smoothly decelerates and deflects steering away from nearby static & moving
// obstacles using the exact polygon closest-point Jacobian + relative velocity.
class PlanarCbfFilter {
 public:
  PlanarCbfConfig cfg;

  PlanarCbfResult filter(const SceneSnapshot& scene, double x, double y, double yaw,
                         double v_ref, double w_ref, double wmax,
                         const std::vector<DynamicObstacleTrack>* dynamic_tracks = nullptr,
                         const SceneSnapshot* fast_scene = nullptr) const {
    PlanarCbfResult res{v_ref, w_ref, false, 1e9};
    if (!scene.valid() || v_ref <= 1e-4) return res;
    auto nearby = scene.nearest_obstacles(x, y, yaw, cfg.influence_dist_m);
    if (fast_scene != nullptr && fast_scene->valid()) {
      const auto fast_nearby = fast_scene->nearest_obstacles(x, y, yaw, cfg.influence_dist_m);
      nearby.insert(nearby.end(), fast_nearby.begin(), fast_nearby.end());
    }
    const bool has_dyn = (dynamic_tracks != nullptr && !dynamic_tracks->empty());
    if (nearby.empty() && !has_dyn) return res;

    const double d_safe = scene.environment_margin() + cfg.extra_safe_m;
    struct Halfspace {
      double av;
      double aw;
      double rhs;
    };
    std::vector<Halfspace> constraints;
    constraints.reserve(nearby.size() + (has_dyn ? dynamic_tracks->size() : 0));
    bool any_violated = false;
    for (const auto& obs : nearby) {
      res.min_clearance_m = std::min(res.min_clearance_m, obs.clearance);
      // Closest hull point (cx, cy) has body velocity (v - w*cy, w*cx).
      // Closing rate toward obstacle along outward normal (nx, ny):
      //   -h_dot = nx * v + (cx * ny - cy * nx) * w <= gamma * (clearance - d_safe).
      const double av = obs.nx;
      const double aw = obs.cx * obs.ny - obs.cy * obs.nx;
      if (av <= 1e-4 && std::abs(aw) <= 1e-4) continue;
      const double h = obs.clearance - d_safe;
      const double rhs = cfg.gamma * h;
      if (av * v_ref + aw * w_ref > rhs + 1e-6) {
        any_violated = true;
      }
      constraints.push_back({av, aw, rhs});
    }

    // Relative-velocity dynamic obstacle CBF constraints (4.5C):
    //   h_dot = -nx*(v - bvx) - (cx*ny - cy*nx)*w + ny*bvy >= -gamma*h
    //   <=> nx*v + (cx*ny - cy*nx)*w <= gamma*h + (nx*bvx + ny*bvy).
    if (has_dyn) {
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      const double rho = scene.footprint_radius();
      const double dyn_influence = cfg.influence_dist_m + 0.90;  // 1.35 m early dynamic CBF
      for (const auto& tr : *dynamic_tracks) {
        const double dx = tr.x - x;
        const double dy = tr.y - y;
        const double dist = std::hypot(dx, dy);
        const double r_eff = std::clamp(tr.radius, 0.14, 0.70);
        const double clearance = dist - rho - r_eff;
        if (clearance > d_safe + dyn_influence) continue;
        res.min_clearance_m = std::min(res.min_clearance_m, clearance);
        if (dist < 1e-4) continue;
        const double bx = c * dx + s * dy;
        const double by = -s * dx + c * dy;
        const double nx = bx / dist;
        const double ny = by / dist;
        const double bvx = c * tr.vx + s * tr.vy;
        const double bvy = -s * tr.vx + c * tr.vy;
        // Effective front lever arm for steering deflection away from oncoming track.
        const double cx = rho * 0.65 * nx;
        const double cy = rho * 0.65 * ny;
        const double av = nx;
        const double aw = (nx > 0.0 ? (0.35 * ny) : (cx * ny - cy * nx));
        const double h = clearance - d_safe;
        const double obs_recede = nx * bvx + ny * bvy;  // negative when approaching robot!
        const double rhs = cfg.gamma * h + obs_recede;
        if (av * v_ref + aw * w_ref > rhs + 1e-6) {
          any_violated = true;
        }
        constraints.push_back({av, aw, rhs});
      }
    }
    if (!any_violated) return res;

    // Weighted projection onto intersection of CBF halfspaces + box [0, v_ref] x [-wmax, wmax].
    // In weighted metric W = diag(wv, ww), projection of (v, w) onto av*v + aw*w <= rhs is:
    //   delta = (av*v + aw*w - rhs) / (av^2/wv + aw^2/ww)
    //   v -= delta * av / wv,  w -= delta * aw / ww.
    const double inv_wv = 1.0 / std::max(1e-6, cfg.weight_v);
    const double inv_ww = 1.0 / std::max(1e-6, cfg.weight_w);
    double v = v_ref;
    double w = std::clamp(w_ref, -wmax, wmax);
    for (int iter = 0; iter < cfg.iterations; ++iter) {
      bool changed = false;
      for (const auto& c : constraints) {
        const double viol = c.av * v + c.aw * w - c.rhs;
        if (viol > 1e-6) {
          const double denom = c.av * c.av * inv_wv + c.aw * c.aw * inv_ww;
          if (denom > 1e-9) {
            const double step = viol / denom;
            v -= step * c.av * inv_wv;
            w -= step * c.aw * inv_ww;
            changed = true;
          }
        }
      }
      // Never accelerate above v_ref or reverse via forward CBF; respect yaw-rate cap.
      v = std::clamp(v, 0.0, v_ref);
      w = std::clamp(w, -wmax, wmax);
      if (!changed) break;
    }
    res.v = v;
    res.w = w;
    res.active = (std::abs(v - v_ref) > 1e-4 || std::abs(w - w_ref) > 1e-4);
    return res;
  }
};

struct FourWsArcRolloutConfig {
  double base_horizon_m = 1.35;      // Minimum lookahead rollout distance (m)
  double horizon_vel_gain_s = 1.4;   // Extra horizon per m/s of speed
  double max_horizon_m = 1.85;       // Max lookahead rollout distance (m)
  double step_m = 0.10;              // Collision check spacing along each arc (m)
  double max_curvature = 2.0;        // Max 4WS curvature (rad/m, R >= 0.50 m)
  double goal_weight = 1.0;          // Weight on endpoint distance to lookahead goal
  double clear_bonus = 1.35;         // Bonus for full-horizon collision-free travel
  double dev_weight = 0.22;          // Penalty on curvature deviation from nominal
  double side_hysteresis = 0.35;     // Penalty for flipping dodge side mid-maneuver
  double speed_weight = 0.25;        // Penalty for dropping speed below v_nom
};

struct FourWsArcRolloutResult {
  double v = 0.0;
  double w = 0.0;
  bool active = false;
  double nominal_clear_m = 0.0;
  double selected_clear_m = 0.0;
};

// 50 Hz 4WS kinematic multi-arc local rollout selector (Phase A smooth avoidance).
// Evaluates the nominal trajectory arc over 1.35..1.85 m using the exact shared
// SceneSnapshot (URDF polygon + env_margin). In open space, passes (v_nom, w_nom)
// untouched. When an obstacle appears ahead on the nominal arc, samples 15 4WS
// curvature arcs in < 0.05 ms and smoothly steers onto the best collision-free arc
// before the hard braking safety evaluator ever needs to slam v = 0.
class FourWsArcRollout {
 public:
  FourWsArcRolloutConfig cfg;

  void reset() {
    committed_side_ = 0;
    clear_nominal_streak_ = 0;
  }

  FourWsArcRolloutResult select(const SceneSnapshot& scene,
                                double x, double y, double yaw,
                                double v_nom, double w_nom,
                                double goal_x, double goal_y,
                                double min_v, double wmax, double decel) {
    FourWsArcRolloutResult out{v_nom, w_nom, false, 0.0, 0.0};
    if (!scene.valid() || v_nom <= 1e-3 || wmax <= 1e-3) return out;

    const double horizon = std::clamp(
        cfg.base_horizon_m + cfg.horizon_vel_gain_s * v_nom,
        cfg.base_horizon_m, cfg.max_horizon_m);
    const double safe_decel = std::max(0.10, decel);

    auto rollout_arc = [&](double vc, double wc, double& end_x, double& end_y) -> double {
      double px = x, py = y, pyaw = yaw;
      const double ds = cfg.step_m;
      const double dt_s = ds / std::max(0.05, vc);
      double cleared = 0.0;
      const int steps = std::max(1, static_cast<int>(std::ceil(horizon / ds)));
      for (int i = 1; i <= steps; ++i) {
        pyaw += wc * dt_s;
        px += vc * std::cos(pyaw) * dt_s;
        py += vc * std::sin(pyaw) * dt_s;
        if (!scene.clear(px, py, pyaw, 0.0)) break;
        cleared = i * ds;
        end_x = px;
        end_y = py;
      }
      return std::min(cleared, horizon);
    };

    double nom_ex = x, nom_ey = y;
    const double nom_clear = rollout_arc(v_nom, w_nom, nom_ex, nom_ey);
    out.nominal_clear_m = nom_clear;
    out.selected_clear_m = nom_clear;

    // Fast path: nominal 1.35..1.85 m arc is completely clear -> zero weaving.
    if (nom_clear >= horizon - 1e-3) {
      if (++clear_nominal_streak_ >= 20) {
        committed_side_ = 0;
      }
      return out;
    }
    clear_nominal_streak_ = 0;

    // Obstacle detected ahead on nominal arc: sample 15 4WS-feasible curvature arcs.
    const double kappa_nom = std::clamp(w_nom / std::max(0.03, v_nom), -cfg.max_curvature, cfg.max_curvature);
    static constexpr double kOffsets[15] = {
        0.0,
        +0.18, -0.18,
        +0.36, -0.36,
        +0.56, -0.56,
        +0.78, -0.78,
        +1.05, -1.05,
        +1.35, -1.35,
        +1.70, -1.70,
    };

    double best_score = 1e18;
    double best_v = v_nom;
    double best_w = w_nom;
    double best_clear = nom_clear;
    double best_dk = 0.0;
    bool found = false;

    for (double dk : kOffsets) {
      const double kc = std::clamp(kappa_nom + dk, -cfg.max_curvature, cfg.max_curvature);
      double vc = v_nom;
      if (std::abs(vc * kc) > wmax) {
        vc = std::max(min_v, wmax / std::max(1e-6, std::abs(kc)));
      }
      vc = std::min(vc, v_nom);
      const double wc = std::clamp(vc * kc, -wmax, wmax);
      const double eff_k = wc / std::max(0.03, vc);

      double ex = x, ey = y;
      const double clear_m = rollout_arc(vc, wc, ex, ey);
      const double stop_dist = (vc * vc) / (2.0 * safe_decel);
      const double min_safe_m = std::max(0.50, stop_dist + 0.22);
      // Candidate must beat braking distance AND offer meaningfully more clearance than nominal.
      if (clear_m < min_safe_m) continue;
      if (clear_m <= nom_clear + 0.15 && clear_m < horizon - 1e-3) continue;

      const double dist_goal = std::hypot(ex - goal_x, ey - goal_y);
      const double eff_dk = eff_k - kappa_nom;
      double side_pen = 0.0;
      if (committed_side_ != 0 && std::abs(eff_dk) > 0.08) {
        const int cand_side = (eff_dk > 0.0) ? 1 : -1;
        if (cand_side != committed_side_) side_pen = cfg.side_hysteresis;
      }
      const double score =
          cfg.goal_weight * dist_goal
          - cfg.clear_bonus * (clear_m / horizon)
          + cfg.dev_weight * std::abs(eff_dk)
          + side_pen
          + cfg.speed_weight * std::max(0.0, v_nom - vc);
      if (score < best_score) {
        best_score = score;
        best_v = vc;
        best_w = wc;
        best_clear = clear_m;
        best_dk = eff_dk;
        found = true;
      }
    }

    if (found && (std::abs(best_w - w_nom) > 1e-3 || std::abs(best_v - v_nom) > 1e-3)) {
      if (std::abs(best_dk) > 0.08) {
        committed_side_ = (best_dk > 0.0) ? 1 : -1;
      }
      out.v = best_v;
      out.w = best_w;
      out.active = true;
      out.selected_clear_m = best_clear;
    }
    return out;
  }

 private:
  int committed_side_ = 0;
  int clear_nominal_streak_ = 0;
};

struct FourWsLatticeConfig {
  double stage1_len_m = 0.90;        // Stage-1 obstacle avoidance arc length (m)
  double stage2_len_m = 0.90;        // Stage-2 return-to-route S-curve length (m)
  double blend_len_m = 0.20;         // Smooth curvature transition length between k1 and k2 (m)
  double step_m = 0.08;              // Exact URDF polygon collision check spacing (m)
  double max_curvature = 1.75;       // Max 4WS curvature (rad/m, R >= 0.57 m, well within 2.22 4WS limit)
  double max_delta_kappa = 2.80;     // Max |k2 - k1| for crisp close-range S-curve counter-steer
  double goal_weight = 1.0;          // Endpoint distance to lookahead / local target
  double heading_weight = 0.30;      // Terminal heading alignment toward target
  double clear_bonus = 1.40;         // Strong reward for full two-stage collision-free travel
  double smooth_weight = 0.20;       // Curvature & transition smoothness penalty
  double side_hysteresis = 0.35;     // Penalty for flipping dodge side mid-maneuver
  double speed_weight = 0.25;        // Penalty for dropping speed below v_nom
};

struct FourWsLatticePathResult {
  bool ok = false;
  std::vector<std::array<double, 3>> points;  // (x, y, yaw) at ~step_m spacing
  double k1 = 0.0;
  double k2 = 0.0;
  double length_m = 0.0;
  int dodge_side = 0;  // +1 left, -1 right, 0 straight
};

struct FourWsLatticeCmdResult {
  double v = 0.0;
  double w = 0.0;
  bool active = false;
  bool dynamic_triggered = false;
  bool fast_triggered = false;
  bool speed_yielded = false;
  double nominal_clear_m = 0.0;
  double selected_clear_m = 0.0;
  double k1 = 0.0;
  double k2 = 0.0;
};

// Phase B Unified 4WS Two-Stage Kinematic S-Curve Lattice Planner.
// Shared identically by BOTH scan_planner (planner_manager) and navigation_controller (50 Hz):
// generates continuous-curvature two-stage S-curves (dodge out with k1 -> smoothly
// blend -> re-align onto global route with k2, including analytical target-homing k2_aim)
// verified directly against SceneSnapshot (URDF polygon + shared environment_margin).
class FourWsLatticePlanner {
 public:
  FourWsLatticeConfig cfg;

  void reset() {
    committed_side_ = 0;
    clear_nominal_streak_ = 0;
  }

  static double wrap_angle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  // Generate a collision-certified 4WS S-curve path from (sx, sy, syaw) toward (gx, gy).
  // Used by SCANPlannerManager when drone B-spline fails, gets rejected by the controller
  // collision model, or during active local detouring.
  FourWsLatticePathResult plan_path(const SceneSnapshot& scene,
                                    double sx, double sy, double syaw,
                                    double gx, double gy,
                                    int preferred_side = 0) const {
    FourWsLatticePathResult best;
    if (!scene.valid()) return best;
    const double dist_goal = std::hypot(gx - sx, gy - sy);
    if (dist_goal < 0.20) return best;

    const bool start_clear = scene.clear(sx, sy, syaw, 0.0);
    const double start_c0 = start_clear ? 1.0 : scene.min_signed_clearance(sx, sy, syaw);
    if (!start_clear && start_c0 < -0.045) return best;

    const double total_len = std::clamp(dist_goal, 0.70, 2.40);
    // When escaping a close front/corner obstacle (!start_clear), use a short 0.32 m
    // Stage-1 peel-out followed immediately by Stage-2 counter-steer so the rear corner
    // glides past the obstacle instead of swinging outward into it!
    const double l1 = start_clear ? (0.50 * total_len) : std::min(0.32, 0.35 * total_len);
    const double l2 = total_len - l1;
    const double ds = cfg.step_m;
    const int n1 = std::max(3, static_cast<int>(std::round(l1 / ds)));
    const int n2 = std::max(3, static_cast<int>(std::round(l2 / ds)));
    const int n_blend = std::max(1, static_cast<int>(std::round((start_clear ? cfg.blend_len_m : 0.16) / ds)));

    static constexpr double kStage1[11] = {
        0.0, +0.25, -0.25, +0.55, -0.55, +0.90, -0.90, +1.25, -1.25, +1.70, -1.70,
    };
    static constexpr double kStage2Base[7] = {
        0.0, +0.25, -0.25, +0.60, -0.60, +1.00, -1.00,
    };

    double best_score = 1e18;
    std::vector<std::array<double, 3>> stage1_pts;
    std::vector<std::array<double, 3>> cand_pts;
    stage1_pts.reserve(static_cast<size_t>(n1 + 1));
    cand_pts.reserve(static_cast<size_t>(n1 + n2 + 1));

    for (double k1_raw : kStage1) {
      const double k1 = std::clamp(k1_raw, -cfg.max_curvature, cfg.max_curvature);
      stage1_pts.clear();
      double px = sx, py = sy, pyaw = syaw;
      stage1_pts.push_back({px, py, pyaw});
      bool s1_ok = true;
      bool escaping = !start_clear;
      double prev_c = start_c0;
      for (int i = 1; i <= n1; ++i) {
        const double dth = k1 * ds;
        px += ds * std::cos(pyaw + 0.5 * dth);
        py += ds * std::sin(pyaw + 0.5 * dth);
        pyaw = wrap_angle(pyaw + dth);
        if (!scene.clear(px, py, pyaw, 0.0)) {
          if (escaping && i * ds <= 0.32) {
            const double cur_c = scene.min_signed_clearance(px, py, pyaw);
            if (cur_c >= prev_c + 0.003 && cur_c >= -0.045) {
              prev_c = cur_c;
              stage1_pts.push_back({px, py, pyaw});
              continue;
            }
          }
          s1_ok = false;
          break;
        }
        escaping = false;
        stage1_pts.push_back({px, py, pyaw});
      }
      if (!s1_ok || escaping) continue;

      // Analytical Stage-2 target-homing curvature from Stage-1 midpoint straight to (gx, gy).
      const double mx = px, my = py, myaw = pyaw;
      const double rem_d = std::hypot(gx - mx, gy - my);
      const double aim_err = wrap_angle(std::atan2(gy - my, gx - mx) - myaw);
      const double k2_aim = std::clamp(
          2.0 * std::sin(aim_err) / std::max(0.35, rem_d),
          -cfg.max_curvature, cfg.max_curvature);

      std::array<double, 8> k2_list{};
      k2_list[0] = k2_aim;
      for (int j = 0; j < 7; ++j) k2_list[j + 1] = kStage2Base[j];

      for (double k2_raw : k2_list) {
        const double k2 = std::clamp(k2_raw, -cfg.max_curvature, cfg.max_curvature);
        if (std::abs(k2 - k1) > cfg.max_delta_kappa) continue;

        cand_pts = stage1_pts;
        double qx = mx, qy = my, qyaw = myaw;
        bool s2_ok = true;
        double min_goal_d = std::hypot(gx - qx, gy - qy);
        int reached_idx = static_cast<int>(cand_pts.size()) - 1;
        for (int i = 1; i <= n2; ++i) {
          const double alpha = std::min(1.0, static_cast<double>(i) / static_cast<double>(n_blend));
          const double k_cur = (1.0 - alpha) * k1 + alpha * k2;
          const double dth = k_cur * ds;
          qx += ds * std::cos(qyaw + 0.5 * dth);
          qy += ds * std::sin(qyaw + 0.5 * dth);
          qyaw = wrap_angle(qyaw + dth);
          if (!scene.clear(qx, qy, qyaw, 0.0)) {
            s2_ok = false;
            break;
          }
          cand_pts.push_back({qx, qy, qyaw});
          const double gd = std::hypot(gx - qx, gy - qy);
          if (gd < min_goal_d) {
            min_goal_d = gd;
            reached_idx = static_cast<int>(cand_pts.size()) - 1;
          }
          if (gd < 0.12) break;
        }
        if (!s2_ok) continue;

        // Trim tail if the path already passed closest approach to goal.
        if (reached_idx + 1 < static_cast<int>(cand_pts.size()) && reached_idx >= n1) {
          cand_pts.resize(static_cast<size_t>(reached_idx + 1));
        }
        const auto& end_pt = cand_pts.back();
        const double end_d = std::hypot(gx - end_pt[0], gy - end_pt[1]);
        // Must make meaningful forward progress toward goal.
        if (end_d > dist_goal - 0.15 && dist_goal > 0.60) continue;

        const double end_aim = std::abs(wrap_angle(std::atan2(gy - end_pt[1], gx - end_pt[0]) - end_pt[2]));
        double side_pen = 0.0;
        const int cand_side = (k1 > 0.08) ? 1 : ((k1 < -0.08) ? -1 : 0);
        if (preferred_side != 0 && cand_side != 0 && cand_side != preferred_side) {
          side_pen = cfg.side_hysteresis;
        }
        const double score =
            cfg.goal_weight * end_d
            + cfg.heading_weight * (end_d > 0.20 ? end_aim : 0.0)
            + cfg.smooth_weight * (std::abs(k1) + 0.6 * std::abs(k2) + 0.35 * std::abs(k2 - k1))
            + side_pen;
        if (score < best_score) {
          best_score = score;
          best.ok = true;
          best.points = cand_pts;
          best.k1 = k1;
          best.k2 = k2;
          best.length_m = static_cast<double>(cand_pts.size() - 1) * ds;
          best.dodge_side = cand_side;
        }
      }
    }
    return best;
  }

  // 50 Hz Two-Stage S-Curve command selector for NavigationController (4.5B + 4.5C + 4.6).
  // Supports slow full SceneSnapshot + instant fast-stream /cloud SceneSnapshot (<50 ms)
  // + time-predicted moving tracks + speed-yield modulation for sudden crossing obstacles.
  FourWsLatticeCmdResult select_command(const SceneSnapshot& scene,
                                        double x, double y, double yaw,
                                        double v_nom, double w_nom,
                                        double goal_x, double goal_y,
                                        double min_v, double wmax, double decel,
                                        const std::vector<DynamicObstacleTrack>* dynamic_tracks = nullptr,
                                        const SceneSnapshot* fast_scene = nullptr) {
    FourWsLatticeCmdResult out{v_nom, w_nom, false, false, false, false, 0.0, 0.0, 0.0, 0.0};
    if (!scene.valid() || v_nom <= 1e-3 || wmax <= 1e-3) return out;

    const bool has_dyn = (dynamic_tracks != nullptr && !dynamic_tracks->empty());
    const bool has_fast = (fast_scene != nullptr && fast_scene->valid());
    const double ds = cfg.step_m;
    // Extend rollout horizon to 2.6 m when live moving tracks exist so oncoming
    // pedestrians are proactively sidestepped 2.5..3.0 m in advance (matching 4WS wmax physics).
    const double l1 = has_dyn ? std::max(cfg.stage1_len_m, 1.30) : cfg.stage1_len_m;
    const double l2 = has_dyn ? std::max(cfg.stage2_len_m, 1.30) : cfg.stage2_len_m;
    const double horizon = l1 + l2;
    const double safe_decel = std::max(0.10, decel);

    auto pose_clear = [&](double px, double py, double pyaw, double t_s,
                          bool* hit_dyn = nullptr, bool* hit_fast = nullptr,
                          double* dyn_sep = nullptr) -> bool {
      if (!scene.clear(px, py, pyaw, 0.0)) return false;
      if (has_fast && !fast_scene->clear(px, py, pyaw, 0.0)) {
        if (hit_fast) *hit_fast = true;
        return false;
      }
      if (has_dyn) {
        double sep = 1e9;
        if (!dynamic_tracks_clear_at(scene, px, py, pyaw, t_s, *dynamic_tracks, &sep)) {
          if (hit_dyn) *hit_dyn = true;
          return false;
        }
        if (dyn_sep) *dyn_sep = std::min(*dyn_sep, sep);
      }
      return true;
    };

    auto rollout_single = [&](double vc, double wc, bool& hit_dyn, bool& hit_fast) -> double {
      double px = x, py = y, pyaw = yaw;
      const double dt_s = ds / std::max(0.05, vc);
      const int steps = std::max(1, static_cast<int>(std::ceil(horizon / ds)));
      double cleared = 0.0;
      hit_dyn = false;
      hit_fast = false;
      for (int i = 1; i <= steps; ++i) {
        pyaw += wc * dt_s;
        px += vc * std::cos(pyaw) * dt_s;
        py += vc * std::sin(pyaw) * dt_s;
        if (!pose_clear(px, py, pyaw, i * dt_s, &hit_dyn, &hit_fast)) break;
        cleared = i * ds;
      }
      return std::min(cleared, horizon);
    };

    bool nom_hit_dyn = false;
    bool nom_hit_fast = false;
    const double nom_clear = rollout_single(v_nom, w_nom, nom_hit_dyn, nom_hit_fast);
    out.nominal_clear_m = nom_clear;
    out.selected_clear_m = nom_clear;

    // Fast path: full nominal horizon is clear of static, fast-stream & predicted dynamic obstacles!
    if (nom_clear >= horizon - 1e-3) {
      if (++clear_nominal_streak_ >= 20) committed_side_ = 0;
      return out;
    }
    clear_nominal_streak_ = 0;

    const double kappa_nom = std::clamp(w_nom / std::max(0.03, v_nom), -cfg.max_curvature, cfg.max_curvature);
    static constexpr double kOffsets1[9] = {
        0.0, +0.28, -0.28, +0.62, -0.62, +1.05, -1.05, +1.65, -1.65,
    };
    static constexpr double kStage2[3] = {0.0, +0.60, -0.60};

    // Phase 4.6.2 + 4.6.4 Close-Proximity Monotonic Escape + Real-Time Latency Cap:
    // Use 0.08 m fine spacing when escaping a close obstacle, and 0.12 m spacing in normal
    // cruise so worst-case 50 Hz Lattice search stays < 1.0 ms even with require_observed=true!
    const bool start_slow_clear = scene.clear(x, y, yaw, 0.0);
    const bool start_fast_clear = !has_fast || fast_scene->clear(x, y, yaw, 0.0);
    const bool start_in_close = (!start_slow_clear || !start_fast_clear);
    const double eff_ds = start_in_close ? 0.08 : 0.12;
    const int n1_base = std::max(3, static_cast<int>(std::round(l1 / eff_ds)));
    const int n2_base = std::max(3, static_cast<int>(std::round(l2 / eff_ds)));
    const int n1 = start_in_close ? std::max(3, static_cast<int>(std::round(0.32 / eff_ds))) : n1_base;
    const int n2 = start_in_close ? std::max(4, (n1_base + n2_base) - n1) : n2_base;
    const int n_blend = std::max(1, static_cast<int>(std::round((start_in_close ? 0.16 : cfg.blend_len_m) / eff_ds)));
    const double start_slow_c0 = start_slow_clear ? 1.0 : scene.min_signed_clearance(x, y, yaw);
    const double start_fast_c0 = start_fast_clear ? 1.0 : fast_scene->min_signed_clearance(x, y, yaw);
    const bool can_close_escape =
        start_in_close && start_slow_c0 >= -0.045 && start_fast_c0 >= -0.045;

    // Phase 4.6 Speed-Yielding: when facing a crossing/oncoming dynamic obstacle,
    // sudden fast-stream obstacle, or close-proximity escape, evaluate BOTH full speed
    // v_nom AND a gentle yield speed so the robot peels away smoothly at low speed.
    std::array<double, 2> speed_tiers{v_nom, v_nom};
    int num_tiers = 1;
    if (start_in_close && v_nom > min_v + 0.02) {
      speed_tiers[0] = std::max(min_v, std::min(v_nom, 0.14));
      speed_tiers[1] = v_nom;
      num_tiers = 2;
    } else if ((nom_hit_dyn || nom_hit_fast) && v_nom > min_v + 0.04) {
      speed_tiers[1] = std::max(min_v, 0.52 * v_nom);
      num_tiers = 2;
    }

    double best_score = 1e18;
    double best_v = v_nom, best_w = w_nom, best_clear = nom_clear;
    double best_k1 = kappa_nom, best_k2 = kappa_nom, best_dk = 0.0;
    bool found = false;

    for (int tier = 0; tier < num_tiers; ++tier) {
      const double tier_v = speed_tiers[tier];
      for (double dk1 : kOffsets1) {
        const double k1 = std::clamp(kappa_nom + dk1, -cfg.max_curvature, cfg.max_curvature);
        double vc = tier_v;
        if (std::abs(vc * k1) > wmax) {
          vc = std::max(min_v, wmax / std::max(1e-6, std::abs(k1)));
        }
        vc = std::min(vc, tier_v);
        const double wc = std::clamp(vc * k1, -wmax, wmax);
        const double eff_k1 = wc / std::max(0.03, vc);
        const double dt_step = eff_ds / std::max(0.05, vc);

        // Roll out Stage 1 (0..l1) with time-indexed dynamic obstacle prediction
        // + directional monotonic close-escape verification when start_in_close.
        double px = x, py = y, pyaw = yaw;
        double s1_clear = 0.0;
        double s1_min_dyn_sep = 1e9;
        bool s1_full = true;
        bool escaping_slow = !start_slow_clear;
        bool escaping_fast = !start_fast_clear;
        double prev_slow_c = start_slow_c0;
        double prev_fast_c = start_fast_c0;
        if (start_in_close && !can_close_escape) continue;

        for (int i = 1; i <= n1; ++i) {
          const double dth = eff_k1 * eff_ds;
          px += eff_ds * std::cos(pyaw + 0.5 * dth);
          py += eff_ds * std::sin(pyaw + 0.5 * dth);
          pyaw = wrap_angle(pyaw + dth);
          const double t_step = i * dt_step;
          if (escaping_slow || escaping_fast) {
            if (i * eff_ds > 0.32) { s1_full = false; s1_clear = 0.0; break; }
            const bool cur_slow_ok = scene.clear(px, py, pyaw, 0.0);
            if (!cur_slow_ok) {
              if (!escaping_slow) { s1_full = false; break; }
              const double cc = scene.min_signed_clearance(px, py, pyaw);
              if (cc < prev_slow_c + 0.003 || cc < -0.045) { s1_full = false; s1_clear = 0.0; break; }
              prev_slow_c = cc;
            } else {
              escaping_slow = false;
            }
            const bool cur_fast_ok = !has_fast || fast_scene->clear(px, py, pyaw, 0.0);
            if (!cur_fast_ok) {
              if (!escaping_fast) { s1_full = false; break; }
              const double fc = fast_scene->min_signed_clearance(px, py, pyaw);
              if (fc < prev_fast_c + 0.003 || fc < -0.045) { s1_full = false; s1_clear = 0.0; break; }
              prev_fast_c = fc;
            } else {
              escaping_fast = false;
            }
            if (has_dyn) {
              double sep = 1e9;
              if (!dynamic_tracks_clear_at(scene, px, py, pyaw, t_step, *dynamic_tracks, &sep)) {
                s1_full = false;
                break;
              }
              s1_min_dyn_sep = std::min(s1_min_dyn_sep, sep);
            }
            s1_clear = i * eff_ds;
            continue;
          }
          if (!pose_clear(px, py, pyaw, t_step, nullptr, nullptr, &s1_min_dyn_sep)) {
            s1_full = false;
            break;
          }
          s1_clear = i * eff_ds;
        }
        if (escaping_slow || escaping_fast) continue;

        const double stop_dist = (vc * vc) / (2.0 * safe_decel);
        const double min_safe_m = (nom_hit_dyn || nom_hit_fast) ? std::max(0.35, stop_dist + 0.12)
                                                                : std::max(0.55, stop_dist + 0.22);
        if (!s1_full) {
          if (s1_clear < min_safe_m) continue;
          if (!nom_hit_dyn && s1_clear <= nom_clear + 0.15) continue;
          if (nom_hit_dyn && s1_clear + 1e-3 < nom_clear) continue;
          const double dist_goal = std::hypot(px - goal_x, py - goal_y);
          const double eff_dk = eff_k1 - kappa_nom;
          double side_pen = 0.0;
          if (committed_side_ != 0 && std::abs(eff_dk) > 0.08) {
            if (((eff_dk > 0.0) ? 1 : -1) != committed_side_) side_pen = cfg.side_hysteresis;
          }
          double ray_lat_sep = 0.0;
          if (nom_hit_dyn) {
            double min_ray = 1e9;
            for (const auto& tr : *dynamic_tracks) {
              const double spd = std::hypot(tr.vx, tr.vy);
              if (spd < 1e-3) continue;
              const double ux = tr.vx / spd, uy = tr.vy / spd;
              const double rx = px - tr.x, ry = py - tr.y;
              const double lat = std::abs(rx * (-uy) + ry * ux);
              min_ray = std::min(min_ray, lat);
            }
            if (min_ray < 1e8) ray_lat_sep = min_ray;
          }
          const double dyn_pen =
              has_dyn ? (0.65 * std::max(0.0, 0.45 - s1_min_dyn_sep) - 2.20 * std::min(1.0, ray_lat_sep)) : 0.0;
          const double score =
              cfg.goal_weight * dist_goal
              - cfg.clear_bonus * (s1_clear / horizon)
              + cfg.smooth_weight * std::abs(eff_dk)
              + side_pen + dyn_pen
              + cfg.speed_weight * std::max(0.0, v_nom - vc);
          if (score < best_score) {
            best_score = score; best_v = vc; best_w = wc;
            best_clear = s1_clear; best_k1 = eff_k1; best_k2 = eff_k1; best_dk = eff_dk;
            found = true;
          }
          continue;
        }

        // Stage 1 is 100% clear -> expand Stage 2 S-curves (analytical homing + 5 offsets).
        const double mx = px, my = py, myaw = pyaw;
        const double rem_d = std::hypot(goal_x - mx, goal_y - my);
        const double aim_err = wrap_angle(std::atan2(goal_y - my, goal_x - mx) - myaw);
        const double k2_aim = std::clamp(
            2.0 * std::sin(aim_err) / std::max(0.35, rem_d),
            -cfg.max_curvature, cfg.max_curvature);

        std::array<double, 4> k2_cands{k2_aim, kStage2[0], kStage2[1], kStage2[2]};
        for (double k2_raw : k2_cands) {
          const double k2 = std::clamp(k2_raw, -cfg.max_curvature, cfg.max_curvature);
          if (std::abs(k2 - eff_k1) > cfg.max_delta_kappa) continue;
          double qx = mx, qy = my, qyaw = myaw;
          double total_clear = s1_clear;
          double min_dyn_sep = s1_min_dyn_sep;
          for (int i = 1; i <= n2; ++i) {
            const double alpha = std::min(1.0, static_cast<double>(i) / static_cast<double>(n_blend));
            const double k_cur = (1.0 - alpha) * eff_k1 + alpha * k2;
            const double dth = k_cur * eff_ds;
            qx += eff_ds * std::cos(qyaw + 0.5 * dth);
            qy += eff_ds * std::sin(qyaw + 0.5 * dth);
            qyaw = wrap_angle(qyaw + dth);
            if (!pose_clear(qx, qy, qyaw, (n1 + i) * dt_step, nullptr, nullptr, &min_dyn_sep)) break;
            total_clear = s1_clear + i * eff_ds;
          }
          if (total_clear < min_safe_m) continue;
          if (total_clear <= nom_clear + 0.15 && total_clear < horizon - 1e-3) continue;

          const double dist_goal = std::hypot(qx - goal_x, qy - goal_y);
          const double end_aim = std::abs(wrap_angle(std::atan2(goal_y - qy, goal_x - qx) - qyaw));
          const double eff_dk = eff_k1 - kappa_nom;
          double side_pen = 0.0;
          if (committed_side_ != 0 && std::abs(eff_dk) > 0.08) {
            if (((eff_dk > 0.0) ? 1 : -1) != committed_side_) side_pen = cfg.side_hysteresis;
          }
          const double dyn_pen = has_dyn ? 0.65 * std::max(0.0, 0.45 - min_dyn_sep) : 0.0;
          const double score =
              cfg.goal_weight * dist_goal
              + cfg.heading_weight * (dist_goal > 0.25 ? end_aim : 0.0)
              - cfg.clear_bonus * (total_clear / horizon)
              + cfg.smooth_weight * (std::abs(eff_dk) + 0.30 * std::abs(k2 - eff_k1))
              + side_pen + dyn_pen
              + cfg.speed_weight * std::max(0.0, v_nom - vc);
          if (score < best_score) {
            best_score = score; best_v = vc; best_w = wc;
            best_clear = total_clear; best_k1 = eff_k1; best_k2 = k2; best_dk = eff_dk;
            found = true;
          }
        }
      }
    }

    if (found && (std::abs(best_w - w_nom) > 1e-3 || std::abs(best_v - v_nom) > 1e-3)) {
      if (std::abs(best_dk) > 0.08) committed_side_ = (best_dk > 0.0) ? 1 : -1;
      out.v = best_v;
      out.w = best_w;
      out.active = true;
      out.dynamic_triggered = nom_hit_dyn;
      out.fast_triggered = nom_hit_fast;
      out.speed_yielded = (best_v < v_nom - 0.02);
      out.selected_clear_m = best_clear;
      out.k1 = best_k1;
      out.k2 = best_k2;
    }
    return out;
  }

 private:
  int committed_side_ = 0;
  int clear_nominal_streak_ = 0;
};

// ---------------------------------------------------------------------------
// 7. Arrival Pose-Convergence Gate (Phase 4.6.5): ArrivalSettlePolicy
//    Prevents declaring ARRIVED while SLAM backend is still pulling back
//    post-rotation pose lag (e.g., +1 cm/s drift after a 150 deg final pivot).
//    - Requires wheel odom stationary AND /body_pose quiet within
//      (max_drift_xy_m, max_drift_yaw_rad) for >= max(confirm_s, min_pose_stable_s).
//    - Caps total wait at max_wait_s so sensor noise can never deadlock arrival.
// ---------------------------------------------------------------------------
struct ArrivalSettleResult {
  bool ready_to_arrive = false;
  bool waiting_for_pose_convergence = false;
  double stable_elapsed_s = 0.0;
  double total_elapsed_s = 0.0;
  double drift_xy_m = 0.0;
};

class ArrivalSettlePolicy {
 public:
  double min_pose_stable_s = 1.2;
  double max_wait_s = 6.0;
  double max_drift_xy_m = 0.004;
  double max_drift_yaw_rad = 0.015;

  void reset() {
    active_ = false;
    first_enter_s_ = 0.0;
    stable_since_s_ = 0.0;
    anchor_x_ = 0.0;
    anchor_y_ = 0.0;
    anchor_yaw_ = 0.0;
  }

  ArrivalSettleResult update(bool odom_stationary, double x, double y, double yaw,
                             double now_s, double confirm_s) {
    ArrivalSettleResult out;
    if (!odom_stationary) {
      reset();
      return out;
    }
    if (!active_) {
      active_ = true;
      first_enter_s_ = now_s;
      stable_since_s_ = now_s;
      anchor_x_ = x;
      anchor_y_ = y;
      anchor_yaw_ = yaw;
      return out;
    }
    const double dxy = std::hypot(x - anchor_x_, y - anchor_y_);
    const double dyaw =
        std::abs(std::atan2(std::sin(yaw - anchor_yaw_), std::cos(yaw - anchor_yaw_)));
    out.drift_xy_m = dxy;
    out.total_elapsed_s = std::max(0.0, now_s - first_enter_s_);

    if (dxy > max_drift_xy_m || dyaw > max_drift_yaw_rad) {
      anchor_x_ = x;
      anchor_y_ = y;
      anchor_yaw_ = yaw;
      stable_since_s_ = now_s;
      out.waiting_for_pose_convergence = true;
      out.stable_elapsed_s = 0.0;
      if (out.total_elapsed_s >= max_wait_s) {
        out.ready_to_arrive = true;
        out.waiting_for_pose_convergence = false;
      }
      return out;
    }

    out.stable_elapsed_s = std::max(0.0, now_s - stable_since_s_);
    const double req_s = std::max(confirm_s, min_pose_stable_s);
    if (out.stable_elapsed_s >= req_s || out.total_elapsed_s >= max_wait_s) {
      out.ready_to_arrive = true;
    } else if (out.stable_elapsed_s >= confirm_s) {
      out.waiting_for_pose_convergence = true;
    }
    return out;
  }

 private:
  bool active_ = false;
  double first_enter_s_ = 0.0;
  double stable_since_s_ = 0.0;
  double anchor_x_ = 0.0;
  double anchor_y_ = 0.0;
  double anchor_yaw_ = 0.0;
};

}  // namespace navigation
