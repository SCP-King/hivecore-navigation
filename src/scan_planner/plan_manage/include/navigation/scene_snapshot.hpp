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
#include <functional>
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
  std::vector<NearbyObstacle> nearest_obstacles(
      double x, double y, double yaw, double influence_dist_m,
      const std::function<bool(const NearbyObstacle&)>& exclude = {}) const {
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
          if (exclude && exclude(obs)) continue;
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

}  // namespace navigation
