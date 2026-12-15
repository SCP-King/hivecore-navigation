#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

// Read-only fusion of a short-term local cell and the immutable global cell.
// Values: -1 unknown, 0 free, 100 occupied. Local explicit observations win;
// local unknown must never override the global reference.
inline double gridCellCenter(double origin, int index, double resolution) {
  return origin + (index + 0.5) * resolution;
}

inline int fuseOccupancy2D(int local, int global)
{
  if (local == 100) return 100;
  if (local == 0) return 0;
  if (global == 100) return 100;
  if (global == 0) return 0;
  return -1;
}

// Pure static-vs-dynamic persistence gate for session posterior map updates.
// Moving/predicted dynamic obstacles (and their recent suppression zones) are
// strictly excluded from session-persistent static storage while still blocking
// instantaneous local planning.
struct StaticPersistenceConfig {
  double confirm_dwell_s = 6.5;          // continuous stationary dwell before persisting
  int min_confirm_hits = 8;              // minimum consecutive scan hits
  double min_confirm_range_m = 0.45;     // never persist near-body blind-zone returns
  double max_confirm_range_m = 6.5;      // only promote within clear mid-range lidar zone
  double dynamic_suppress_ttl_s = 30.0;  // keep moving-target footprint suppressed for 30 s
  int dynamic_suppress_radius_cells = 5; // 0.50 m at 0.10 m resolution
  double near_body_evict_s = 0.8;        // clear vanished ghost inside near-body core fast
  double visible_evict_range_m = 4.5;    // active lidar check range for moved objects
  double visible_evict_s = 1.8;          // evict moved-away session obstacle after 1.8 s unseen
};

struct LiveOccTrack {
  double first_s = 0.0;
  int hits = 0;
};

inline bool shouldPromoteStationaryObstacle(
    const LiveOccTrack& track,
    double now_s,
    double dist_to_robot_m,
    bool dynamically_suppressed,
    const StaticPersistenceConfig& cfg = StaticPersistenceConfig{})
{
  if (dynamically_suppressed) return false;
  if (!(dist_to_robot_m >= cfg.min_confirm_range_m && dist_to_robot_m <= cfg.max_confirm_range_m)) return false;
  if (track.hits < cfg.min_confirm_hits) return false;
  return (now_s - track.first_s) >= cfg.confirm_dwell_s;
}

// Latest-scan-wins eviction for session-persistent obstacles when a previously
// stationary object (person, cart, chair) moves away in crowded environments.
inline bool shouldEvictSessionOccupied(
    double now_s,
    double last_live_hit_s,
    double dist_to_robot_m,
    bool live_ray_free,
    bool observed_nearby,
    const StaticPersistenceConfig& cfg = StaticPersistenceConfig{})
{
  if (live_ray_free) return true;
  const double unseen_s = std::max(0.0, now_s - last_live_hit_s);
  if (dist_to_robot_m < cfg.min_confirm_range_m && unseen_s >= cfg.near_body_evict_s) {
    return true;
  }
  if (dist_to_robot_m <= cfg.visible_evict_range_m && observed_nearby && unseen_s >= cfg.visible_evict_s) {
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// PoseDriftGuard: blocks persistent posterior map writes during:
//   1. Rotation or high-angular-rate turning (+ 0.65 s post-rotation settle)
//      to eliminate rotational TF/scan-lag wall smearing.
//   2. Stationary SLAM drift (map pose moves > 0.10 m or > 2.5 deg while wheel
//      odometry reports v < 0.03 m/s and w < 0.03 rad/s).
//   3. Moving map-vs-odom discrepancy (> 0.30 m or > 7 deg over 5 s) or jumps.
// Instantaneous obstacle avoidance (fused_2d_) is NEVER blocked.
// ---------------------------------------------------------------------------
struct PoseDriftGuard {
  double rot_rate_thresh_radps = 0.08;
  double rot_settle_cooldown_s = 0.65;
  double stationary_v_thresh_mps = 0.03;
  double stationary_w_thresh_radps = 0.03;
  double stationary_drift_xy_m = 0.10;
  double stationary_drift_yaw_rad = 0.044;  // ~2.5 deg
  double odom_window_s = 5.0;
  double odom_drift_xy_m = 0.30;
  double odom_drift_yaw_rad = 0.122;        // ~7.0 deg

  void reset() {
    has_prev_ = false;
    has_stationary_anchor_ = false;
    drift_frozen_ = false;
    freeze_reason_.clear();
    rot_cooldown_until_s_ = 0.0;
    window_.clear();
  }

  static double wrapAngle(double a) {
    return std::atan2(std::sin(a), std::cos(a));
  }

  void update(double x, double y, double yaw, double odom_vx, double odom_vy, double odom_wz, double now_s) {
    if (!std::isfinite(x + y + yaw + odom_vx + odom_vy + odom_wz + now_s)) return;
    const double odom_v = std::hypot(odom_vx, odom_vy);
    const bool rotating_cmd = std::abs(odom_wz) > rot_rate_thresh_radps;
    if (rotating_cmd) {
      rot_cooldown_until_s_ = std::max(rot_cooldown_until_s_, now_s + rot_settle_cooldown_s);
    }

    if (has_prev_) {
      const double dt = now_s - prev_t_;
      if (dt > 0.005 && dt <= 1.0) {
        const double dp = std::hypot(x - prev_x_, y - prev_y_);
        const double dyaw = std::abs(wrapAngle(yaw - prev_yaw_));
        const double map_w = dyaw / dt;
        if (map_w > 0.12) {
          rot_cooldown_until_s_ = std::max(rot_cooldown_until_s_, now_s + rot_settle_cooldown_s);
        }
        // Sudden single-step pose jump well above physical motion
        if (dp > (odom_v + 0.35) * dt + 0.15 || dyaw > (std::abs(odom_wz) + 0.50) * dt + 0.12) {
          drift_frozen_ = true;
          freeze_reason_ = "pose_jump";
        }
        // Sliding-window map-vs-odom consistency
        const double xy_err = std::abs(dp - odom_v * dt);
        const double yaw_err = std::abs(wrapAngle(yaw - prev_yaw_) - odom_wz * dt);
        window_.push_back({now_s, xy_err, yaw_err});
        while (!window_.empty() && now_s - window_.front().t > odom_window_s) {
          window_.pop_front();
        }
        double sum_xy = 0.0, sum_yaw = 0.0;
        for (const auto& s : window_) {
          sum_xy += s.xy_err;
          sum_yaw += s.yaw_err;
        }
        if (sum_xy > odom_drift_xy_m || sum_yaw > odom_drift_yaw_rad) {
          drift_frozen_ = true;
          freeze_reason_ = "odom_map_drift";
        }
      }
    }

    // Stationary drift anchor: catches slow SLAM drift while parked (e.g. 1.36 m / 13 deg)
    const bool stationary = (odom_v < stationary_v_thresh_mps && std::abs(odom_wz) < stationary_w_thresh_radps);
    if (stationary) {
      if (!has_stationary_anchor_) {
        anchor_x_ = x;
        anchor_y_ = y;
        anchor_yaw_ = yaw;
        has_stationary_anchor_ = true;
      } else {
        const double dxy = std::hypot(x - anchor_x_, y - anchor_y_);
        const double dy = std::abs(wrapAngle(yaw - anchor_yaw_));
        if (dxy > stationary_drift_xy_m || dy > stationary_drift_yaw_rad) {
          drift_frozen_ = true;
          freeze_reason_ = "stationary_pose_drift";
        }
      }
    } else {
      has_stationary_anchor_ = false;
    }

    prev_x_ = x;
    prev_y_ = y;
    prev_yaw_ = yaw;
    prev_t_ = now_s;
    has_prev_ = true;
  }

  // Called when FastScanToPriorAligner confirms live scan is cleanly back on prior walls.
  void noteAlignedRecovery(double x, double y, double yaw) {
    drift_frozen_ = false;
    freeze_reason_.clear();
    window_.clear();
    anchor_x_ = x;
    anchor_y_ = y;
    anchor_yaw_ = yaw;
    has_stationary_anchor_ = true;
  }

  bool rotationBlocked(double now_s) const { return now_s < rot_cooldown_until_s_; }
  bool driftFrozen() const { return drift_frozen_; }
  bool writeBlocked(double now_s) const { return drift_frozen_ || rotationBlocked(now_s); }

  std::string reason(double now_s) const {
    if (drift_frozen_) return freeze_reason_.empty() ? "pose_drift" : freeze_reason_;
    if (rotationBlocked(now_s)) return "rotation_smear_guard";
    return "ok";
  }

 private:
  struct Sample { double t, xy_err, yaw_err; };
  bool has_prev_ = false;
  double prev_x_ = 0.0, prev_y_ = 0.0, prev_yaw_ = 0.0, prev_t_ = 0.0;
  bool has_stationary_anchor_ = false;
  double anchor_x_ = 0.0, anchor_y_ = 0.0, anchor_yaw_ = 0.0;
  double rot_cooldown_until_s_ = 0.0;
  bool drift_frozen_ = false;
  std::string freeze_reason_;
  std::deque<Sample> window_;
};

// ---------------------------------------------------------------------------
// FastScanToPriorAligner: < 1 ms 2-D coarse-to-fine correlative scan-to-prior
// matcher backed by an O(W*H) Chamfer distance field on the immutable prior grid.
//   - Distinguishes "drifted prior walls" from "genuinely new furniture"
//   - Outputs exact (dx, dy, dyaw) correction for one-click fast relocalization
// ---------------------------------------------------------------------------
struct PriorAlignmentResult {
  bool valid = false;
  bool misaligned = false;
  bool suggestion_ready = false;
  int sample_count = 0;
  double raw_inlier_ratio = 1.0;
  double raw_mean_dist_m = 0.0;
  double aligned_inlier_ratio = 1.0;
  double aligned_mean_dist_m = 0.0;
  double dx = 0.0;
  double dy = 0.0;
  double dyaw = 0.0;
};

class FastScanToPriorAligner {
 public:
  void buildDistanceField(const std::vector<int8_t>& global_grid,
                          int w, int h, double ox, double oy, double res) {
    w_ = w;
    h_ = h;
    ox_ = ox;
    oy_ = oy;
    res_ = res;
    dist_m_.clear();
    if (w <= 0 || h <= 0 || res <= 1e-4 || static_cast<int>(global_grid.size()) < w * h) return;

    const float kCap = 1.0f;
    const float kCard = static_cast<float>(res);
    const float kDiag = static_cast<float>(res * 1.41421356);
    dist_m_.assign(static_cast<size_t>(w) * h, kCap);
    for (int i = 0; i < w * h; ++i) {
      if (global_grid[i] >= 100) dist_m_[i] = 0.0f;
    }
    // Forward pass (top-left -> bottom-right)
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const size_t idx = static_cast<size_t>(y) * w + x;
        float d = dist_m_[idx];
        if (d == 0.0f) continue;
        if (x > 0) d = std::min(d, dist_m_[idx - 1] + kCard);
        if (y > 0) d = std::min(d, dist_m_[idx - w] + kCard);
        if (x > 0 && y > 0) d = std::min(d, dist_m_[idx - w - 1] + kDiag);
        if (x + 1 < w && y > 0) d = std::min(d, dist_m_[idx - w + 1] + kDiag);
        dist_m_[idx] = d;
      }
    }
    // Backward pass (bottom-right -> top-left)
    for (int y = h - 1; y >= 0; --y) {
      for (int x = w - 1; x >= 0; --x) {
        const size_t idx = static_cast<size_t>(y) * w + x;
        float d = dist_m_[idx];
        if (d == 0.0f) continue;
        if (x + 1 < w) d = std::min(d, dist_m_[idx + 1] + kCard);
        if (y + 1 < h) d = std::min(d, dist_m_[idx + w] + kCard);
        if (x + 1 < w && y + 1 < h) d = std::min(d, dist_m_[idx + w + 1] + kDiag);
        if (x > 0 && y + 1 < h) d = std::min(d, dist_m_[idx + w - 1] + kDiag);
        dist_m_[idx] = d;
      }
    }
  }

  bool ready() const { return !dist_m_.empty() && w_ > 0 && h_ > 0 && res_ > 1e-4; }

  PriorAlignmentResult evaluate(const std::vector<std::array<double, 2>>& live_xy,
                                double robot_x, double robot_y,
                                bool force_search = false) const {
    PriorAlignmentResult out;
    if (!ready() || live_xy.empty()) return out;

    // Collect local points within <= 8.0 m that lie inside the prior map extent.
    std::vector<std::array<double, 2>> rel;
    rel.reserve(std::min<size_t>(live_xy.size(), 180));
    const double max_x = ox_ + w_ * res_;
    const double max_y = oy_ + h_ * res_;
    const size_t stride = std::max<size_t>(1, live_xy.size() / 180);
    for (size_t i = 0; i < live_xy.size(); i += stride) {
      const double px = live_xy[i][0], py = live_xy[i][1];
      if (!std::isfinite(px + py)) continue;
      if (px < ox_ || px >= max_x || py < oy_ || py >= max_y) continue;
      const double rx = px - robot_x, ry = py - robot_y;
      if (rx * rx + ry * ry > 64.0) continue;
      rel.push_back({rx, ry});
      if (rel.size() >= 180) break;
    }
    out.sample_count = static_cast<int>(rel.size());
    if (out.sample_count < 20) return out;
    out.valid = true;

    const auto score = [&](double dx, double dy, double dyaw, size_t step,
                           double& out_inlier, double& out_mean) {
      const double c = std::cos(dyaw), s = std::sin(dyaw);
      const double inv_res = 1.0 / res_;
      int cnt = 0, inliers = 0;
      double sum_d = 0.0;
      for (size_t i = 0; i < rel.size(); i += step) {
        const double wx = robot_x + dx + c * rel[i][0] - s * rel[i][1];
        const double wy = robot_y + dy + s * rel[i][0] + c * rel[i][1];
        const int ix = static_cast<int>(std::floor((wx - ox_) * inv_res));
        const int iy = static_cast<int>(std::floor((wy - oy_) * inv_res));
        if (ix < 0 || ix >= w_ || iy < 0 || iy >= h_) {
          sum_d += 1.0;
        } else {
          const float d = dist_m_[static_cast<size_t>(iy) * w_ + ix];
          sum_d += d;
          if (d <= 0.21f) ++inliers;
        }
        ++cnt;
      }
      out_inlier = cnt > 0 ? static_cast<double>(inliers) / cnt : 0.0;
      out_mean = cnt > 0 ? sum_d / cnt : 1.0;
    };

    score(0.0, 0.0, 0.0, 1, out.raw_inlier_ratio, out.raw_mean_dist_m);
    out.aligned_inlier_ratio = out.raw_inlier_ratio;
    out.aligned_mean_dist_m = out.raw_mean_dist_m;

    // Fast path: scan already aligns cleanly with prior walls -> < 0.05 ms!
    if (!force_search && out.raw_inlier_ratio >= 0.55 && out.raw_mean_dist_m <= 0.18) {
      return out;
    }

    // Coarse-to-fine 2-D correlative search (+-1.20 m, +-18 deg) in ~1 ms.
    const size_t coarse_step = std::max<size_t>(1, rel.size() / 64);
    double best_cost = out.raw_mean_dist_m - 0.15 * out.raw_inlier_ratio;
    double best_dx = 0.0, best_dy = 0.0, best_dyaw = 0.0;
    constexpr double kDeg = 3.14159265358979323846 / 180.0;

    for (int ai = -6; ai <= 6; ++ai) {
      const double a = ai * 3.0 * kDeg;
      for (int yi = -6; yi <= 6; ++yi) {
        const double dy = yi * 0.20;
        for (int xi = -6; xi <= 6; ++xi) {
          const double dx = xi * 0.20;
          double inl = 0.0, md = 1.0;
          score(dx, dy, a, coarse_step, inl, md);
          const double cost = md - 0.15 * inl;
          if (cost < best_cost) {
            best_cost = cost;
            best_dx = dx;
            best_dy = dy;
            best_dyaw = a;
          }
        }
      }
    }

    // Fine refinement around coarse winner (+-0.15 m @ 0.05 m, +-3 deg @ 1 deg)
    const double cdx = best_dx, cdy = best_dy, ca = best_dyaw;
    best_cost = 1e9;
    double best_inl = out.raw_inlier_ratio, best_md = out.raw_mean_dist_m;
    for (int ai = -3; ai <= 3; ++ai) {
      const double a = ca + ai * 1.0 * kDeg;
      for (int yi = -3; yi <= 3; ++yi) {
        const double dy = cdy + yi * 0.05;
        for (int xi = -3; xi <= 3; ++xi) {
          const double dx = cdx + xi * 0.05;
          double inl = 0.0, md = 1.0;
          score(dx, dy, a, 1, inl, md);
          const double cost = md - 0.15 * inl;
          if (cost < best_cost) {
            best_cost = cost;
            best_dx = dx;
            best_dy = dy;
            best_dyaw = a;
            best_inl = inl;
            best_md = md;
          }
        }
      }
    }

    out.dx = best_dx;
    out.dy = best_dy;
    out.dyaw = best_dyaw;
    out.aligned_inlier_ratio = best_inl;
    out.aligned_mean_dist_m = best_md;

    const double shift_xy = std::hypot(best_dx, best_dy);
    const double gain = best_inl - out.raw_inlier_ratio;
    const bool large_shift = (shift_xy >= 0.12 || std::abs(best_dyaw) >= 0.044);
    out.suggestion_ready = large_shift && best_inl >= 0.72 && gain >= 0.20;
    out.misaligned = (out.raw_inlier_ratio < 0.35) || (large_shift && best_inl >= 0.75 && gain >= 0.22);
    return out;
  }

 private:
  int w_ = 0, h_ = 0;
  double ox_ = 0.0, oy_ = 0.0, res_ = 0.1;
  std::vector<float> dist_m_;
};
