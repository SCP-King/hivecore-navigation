#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace navigation {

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
  double yield_wait_s = 1.2;
  double corridor_yield_wait_s = yield_wait_s;
  double close_intrusion_yield_wait_s = 1.5;
  double block_escape_dist_m = 0.15;
  double block_clear_hold_s = 1.50;
  double retry_cooldown_s = 1.2;
  double rear_look_cooldown_s = 30.0;
  double rear_look_fail_cooldown_s = 8.0;
  double quota_window_s = 25.0;
  double progress_reset_m = 1.50;
  int max_attempts_per_window = 3;
  int session_max_attempts = 8;

  void reset() {
    window_attempts_.clear();
    total_attempts_ = 0;
    clear_blocked_timer();
    cooldown_until_s_ = 0.0;
    rear_look_cooldown_until_s_ = 0.0;
    has_anchor_ = false;
  }

  void record_reverse_not_beneficial(double now_s) {
    clear_blocked_timer();
    cooldown_until_s_ = std::max(cooldown_until_s_, now_s + retry_cooldown_s);
  }

  void record_blocked_pose(double x, double y) {
    if (!has_block_anchor_) {
      block_anchor_x_ = x;
      block_anchor_y_ = y;
      has_block_anchor_ = true;
    }
  }

  void note_moving_clear(double x, double y, double now_s, bool force_clear = false) {
    if (force_clear) {
      clear_blocked_timer();
      return;
    }
    last_blocked_eval_s_ = 0.0;
    if (clear_since_s_ <= 0.0) clear_since_s_ = now_s;
    const bool escaped = has_block_anchor_ &&
                         std::hypot(x - block_anchor_x_, y - block_anchor_y_) >= block_escape_dist_m;
    const bool held_clear = now_s - clear_since_s_ >= block_clear_hold_s;
    if (escaped || held_clear) clear_blocked_timer();
  }

  void note_moving_clear() {
    clear_blocked_timer();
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
    clear_blocked_timer();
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
    clear_blocked_timer();
    rear_look_cooldown_until_s_ = now_s + rear_look_cooldown_s;
  }

  void record_rear_look_completed(double now_s, bool success) {
    clear_blocked_timer();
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
      last_blocked_eval_s_ = 0.0;
      if (clear_since_s_ <= 0.0) clear_since_s_ = now_s;
      if (now_s - clear_since_s_ >= block_clear_hold_s) clear_blocked_timer();
      return RecoveryDecision::kNone;
    }
    clear_since_s_ = 0.0;
    if (last_blocked_eval_s_ > 0.0 && now_s > last_blocked_eval_s_) {
      blocked_accum_s_ += now_s - last_blocked_eval_s_;
    }
    last_blocked_eval_s_ = now_s;
    const double wait_s = close_front_intrusion
                              ? close_intrusion_yield_wait_s
                              : (corridor_blocked ? corridor_yield_wait_s : yield_wait_s);
    if (blocked_accum_s_ < wait_s) {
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
  void clear_blocked_timer() {
    blocked_accum_s_ = 0.0;
    last_blocked_eval_s_ = 0.0;
    clear_since_s_ = 0.0;
    has_block_anchor_ = false;
  }

  void prune(double now_s) {
    while (!window_attempts_.empty() && now_s - window_attempts_.front() > quota_window_s) {
      window_attempts_.pop_front();
    }
  }

  std::deque<double> window_attempts_;
  int total_attempts_ = 0;
  double blocked_accum_s_ = 0.0;
  double last_blocked_eval_s_ = 0.0;
  double clear_since_s_ = 0.0;
  bool has_block_anchor_ = false;
  double block_anchor_x_ = 0.0, block_anchor_y_ = 0.0;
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
