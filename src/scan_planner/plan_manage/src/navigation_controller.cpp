#include "plan_env/stage_timing.hpp"
// The only production navigation command owner. No path search runs here.
#include <navigation/controller_policies.hpp>
#include <navigation/tracking.hpp>
#include <chassis/chassis_kinematics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <csignal>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/string.hpp>
#include <scan_planner_msgs/msg/navigation_trajectory.hpp>
#include <scan_planner_msgs/msg/execution_progress.hpp>
#include <nlohmann/json.hpp>
#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <optional>
#include <deque>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <iostream>

using Packet = scan_planner_msgs::msg::NavigationTrajectory;
using Progress = scan_planner_msgs::msg::ExecutionProgress;
using Json = nlohmann::json;
using navigation::wrap;

namespace {

constexpr double kHardMaxLinearMps = 0.40;
constexpr double kHardMaxAngularRadps = 0.34;

// Centralized, field-verified controller tuning constants (Single Source of Truth).
struct ControllerTuning {
  // Arrival hysteresis & confirmation
  double arrival_yaw_hysteresis_rad = 0.052;  // +3 deg inside VERIFYING_ARRIVAL
  double final_dock_wmax_radps = 0.18;  // gentle docking yaw rate to avoid post-rotation SLAM lag

  // Curve retention & replan adoption
  double pivot_flip_reject_rad = 0.35;
  double pivot_chord_lookahead_m = 0.35;
  double pivot_chord_min_dist_m = 0.18;
  double keep_curve_clear_lookahead_m = 3.0;
  double keep_curve_extra_margin_m = 0.0;
  double candidate_max_offset_m = 0.60;

  // Alignment & 4WS steering smoothness
  double cruise_pivot_yaw_rad = 1.35;         // ~66 deg in-place pivot threshold (4WS turns <66 deg smoothly)
  double mid_route_align_tol_rad = 0.18;      // ~10 deg alignment completion tolerance
  double start_align_progress_m = 0.20;
  double steering_scale_floor = 0.45;
  double w_slew_rate_radps2 = 0.65;           // gentle angular acceleration limit to eliminate wheel whip
  double decel_ramp_factor = 2.8;

  // Velocity-adaptive lookahead
  double lookahead_min_m = 0.50;
  double lookahead_max_m = 0.85;
  double lookahead_vel_gain_s = 0.8;

  // Curvature-damped forward arc safety check
  double arc_step_s = 0.04;
  double arc_reduction_factor = 0.75;
  int arc_max_reductions = 7;

  // Obstruction / reverse recovery & stagnation
  double reverse_yield_wait_s = 1.2;
  double reverse_retry_cooldown_s = 1.2;
  double reverse_min_travel_m = 0.05;
  double reverse_budget_reset_forward_m = 1.5;
  double stagnation_xy_reset_m = 0.15;
  double stagnation_warn_s = 45.0;
};

constexpr ControllerTuning kTune{};

bool is_obstruction_reason(const std::string& reason) {
  static constexpr const char* kTokens[] = {
      "collision", "curvature", "yaw_rate", "scrub",
      "below_minimum", "occupied", "no_safe", "blocked",
  };
  for (const char* tok : kTokens) {
    if (reason.find(tok) != std::string::npos) return true;
  }
  return false;
}

}  // namespace

class NavigationController : public rclcpp::Node {
 public:
  NavigationController() : Node("n01_navigation_controller") {
    enabled_ = declare_parameter("enabled", false);
    dry_ = declare_parameter("dry_run", false);
    task_ = declare_parameter<std::string>("task_id", "");
    vmax_ = std::clamp(declare_parameter("max_speed_mps", .05), 0.0, kHardMaxLinearMps);
    wmax_ = std::clamp(declare_parameter("max_yaw_rate_radps", .12), 0.0, kHardMaxAngularRadps);
    accel_ = declare_parameter("max_accel_mps2", .04);
    final_yaw_ = declare_parameter("require_final_yaw", false);
    follow_updates_ = declare_parameter("follow_goal_updates", false);
    final_yaw_tolerance_ = declare_parameter("final_yaw_tolerance_rad", 0.087266);
    if (!std::isfinite(final_yaw_tolerance_) || final_yaw_tolerance_ <= 0. || final_yaw_tolerance_ > 0.5)
      throw std::invalid_argument("invalid final_yaw_tolerance_rad");
    expected_ = declare_parameter("require_expected_goal", false);
    expected_x_ = declare_parameter("expected_goal_x", 0.);
    expected_y_ = declare_parameter("expected_goal_y", 0.);
    expected_yaw_enabled_ = declare_parameter("require_expected_goal_yaw", false);
    expected_yaw_ = declare_parameter("expected_goal_yaw", 0.);
    expected_yaw_tol_ = declare_parameter("expected_goal_yaw_tolerance_rad", 0.07);
    arrival_enter_radius_ = declare_parameter("arrival_enter_radius_m", 0.05);
    arrival_exit_radius_ = declare_parameter("arrival_exit_radius_m", 0.07);
    if (!std::isfinite(expected_yaw_) || !std::isfinite(expected_yaw_tol_) ||
        expected_yaw_tol_ <= 0.01 || expected_yaw_tol_ > 0.3 ||
        !std::isfinite(arrival_enter_radius_) || arrival_enter_radius_ < 0.01 || arrival_enter_radius_ > 0.15 ||
        !std::isfinite(arrival_exit_radius_) || arrival_exit_radius_ <= arrival_enter_radius_ || arrival_exit_radius_ > 0.22)
      throw std::invalid_argument("invalid expected goal yaw/arrival radius");
    cbf_enabled_ = declare_parameter("cbf_enabled", true);

    const auto fresh_limit = [&](const char* name, double fallback) {
      const double v = declare_parameter(name, fallback);
      if (!std::isfinite(v) || v < .1 || v > 10.) throw std::invalid_argument(std::string("invalid ") + name);
      return v;
    };
    fresh_limit("feedback.pose_max_age_s", 3.0);
    fresh_limit("feedback.pose_stamp_max_age_s", 3.0);
    fresh_limit("feedback.odom_max_age_s", 3.0);
    fresh_limit("feedback.joints_max_age_s", 3.0);
    fresh_limit("feedback.packet_max_age_s", 3.0);
    fresh_limit("feedback.scene_max_age_s", 3.0);
    fresh_limit("feedback.observed_space_max_age_s", 3.0);
    fresh_limit("arrival.confirm_s", 0.3);

    speed_safety_scale_enabled_ = declare_parameter("speed_safety_scale_enabled", true);
    low_speed_scrub_guard_s_ = declare_parameter("low_speed_scrub_guard_s", 1.0);
    min_moving_speed_ = declare_parameter("min_moving_speed_mps", .05);
    if (!std::isfinite(min_moving_speed_) || min_moving_speed_ < .01 || min_moving_speed_ > .3)
      throw std::invalid_argument("invalid min_moving_speed_mps");
    final_approach_radius_ = declare_parameter("final_approach_radius_m", .50);
    final_approach_stop_ = declare_parameter("final_approach_stop_m", .08);
    final_approach_speed_ = declare_parameter("final_approach_speed_mps", .08);
    watchdog_feedback_s_ = declare_parameter("watchdog.feedback_timeout_s", 3.0);
    watchdog_replan_s_ = declare_parameter("watchdog.replan_timeout_s", 3.0);
    watchdog_steering_s_ = declare_parameter("watchdog.steering_timeout_s", 2.0);
    watchdog_align_s_ = declare_parameter("watchdog.align_timeout_s", 5.0);
    reverse_enabled_ = declare_parameter("recovery.reverse_enabled", true);
    reverse_speed_ = declare_parameter("recovery.reverse_speed_mps", .15);
    reverse_distance_ = declare_parameter("recovery.reverse_distance_m", 1.50);
    reverse_timeout_ = declare_parameter("recovery.reverse_timeout_s", 15.0);
    reverse_max_attempts_ = declare_parameter("recovery.reverse_max_attempts", 3);
    reverse_require_observed_ = declare_parameter("recovery.reverse_require_observed_free", true);
    reverse_use_history_ = declare_parameter("recovery.reverse_use_trajectory_history", true);
    reverse_history_age_s_ = declare_parameter("recovery.reverse_history_age_s", 10.0);
    if (!std::isfinite(reverse_history_age_s_) || reverse_history_age_s_ < 1. || reverse_history_age_s_ > 15.)
      reverse_history_age_s_ = 10.0;
    if (!std::isfinite(reverse_speed_) || reverse_speed_ <= 0. || reverse_speed_ > .2 ||
        !std::isfinite(reverse_distance_) || reverse_distance_ < .1 || reverse_distance_ > 3.0 ||
        !std::isfinite(reverse_timeout_) || reverse_timeout_ < .5 || reverse_timeout_ > 30. ||
        reverse_max_attempts_ < 1 || reverse_max_attempts_ > 5)
      throw std::invalid_argument("invalid reverse recovery parameters");
    if (!std::isfinite(final_approach_radius_) || final_approach_radius_ < .2 || final_approach_radius_ > 1.0 ||
        !std::isfinite(final_approach_stop_) || final_approach_stop_ < .015 ||
        final_approach_stop_ >= final_approach_radius_ ||
        !std::isfinite(final_approach_speed_) || final_approach_speed_ <= 0. || final_approach_speed_ > .3)
      throw std::invalid_argument("invalid final approach parameters");
    if (!std::isfinite(watchdog_feedback_s_) || watchdog_feedback_s_ < .5 ||
        !std::isfinite(watchdog_replan_s_) || watchdog_replan_s_ < .5 ||
        !std::isfinite(watchdog_steering_s_) || watchdog_steering_s_ < .5 ||
        !std::isfinite(watchdog_align_s_) || watchdog_align_s_ < .5)
      throw std::invalid_argument("invalid watchdog parameters");
    if (!std::isfinite(low_speed_scrub_guard_s_) || low_speed_scrub_guard_s_ < .2 || low_speed_scrub_guard_s_ > 5.)
      throw std::invalid_argument("invalid low_speed_scrub_guard_s");

    leg_gate_enabled_ = declare_parameter("leg_gate_enabled", true);
    leg_home_tolerance_ = declare_parameter("leg_home_tolerance_rad", .08);
    leg_home_names_ = declare_parameter<std::vector<std::string>>(
        "leg_home_joint_names",
        std::vector<std::string>{"fl_leg_pitch1", "fl_leg_pitch2", "fr_leg_pitch1", "fr_leg_pitch2",
                                 "rl_leg_pitch1", "rl_leg_pitch2", "rr_leg_pitch1", "rr_leg_pitch2"});
    leg_home_positions_ = declare_parameter<std::vector<double>>(
        "leg_home_joint_positions",
        std::vector<double>{.7853981633974483, -1.3089969389957472, .7853981633974483, -1.3089969389957472,
                            .7853981633974483, -1.3089969389957472, .7853981633974483, -1.3089969389957472});
    if (!std::isfinite(leg_home_tolerance_) || leg_home_tolerance_ <= 0. || leg_home_tolerance_ > .2 ||
        leg_home_names_.size() != leg_home_positions_.size() || leg_home_names_.empty())
      throw std::invalid_argument("invalid leg home gate parameters");

    if (task_.empty() || !std::isfinite(vmax_) || vmax_ < .01 || vmax_ > kHardMaxLinearMps ||
        !std::isfinite(wmax_) || wmax_ <= 0 || wmax_ > kHardMaxAngularRadps || !std::isfinite(accel_) || accel_ <= 0)
      throw std::invalid_argument("invalid navigation task parameters");

    // Configure pure design-pattern policy objects from validated parameters.
    pivot_policy_.enter_yaw_rad = kTune.cruise_pivot_yaw_rad;
    pivot_policy_.start_align_progress_m = kTune.start_align_progress_m;
    recovery_policy_.yield_wait_s = kTune.reverse_yield_wait_s;
    recovery_policy_.corridor_yield_wait_s = kTune.reverse_yield_wait_s;
    recovery_policy_.close_intrusion_yield_wait_s = 0.8;
    recovery_policy_.retry_cooldown_s = kTune.reverse_retry_cooldown_s;
    recovery_policy_.max_attempts_per_window = reverse_max_attempts_;
    recovery_policy_.progress_reset_m = kTune.reverse_budget_reset_forward_m;

    setup_ros_interfaces();
    RCLCPP_INFO(get_logger(), "Unified controller: %s; task=%s; dry_run=%s",
                enabled_ ? "enabled" : "disabled", task_.c_str(), dry_ ? "true" : "false");
  }

  bool exit_requested() const { return exit_requested_.load(); }

  void stop() {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!manual_ && !dry_) cmd_->publish(geometry_msgs::msg::Twist());
  }

 private:
  static double steady() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void setup_ros_interfaces() {
    // Phase 4.6.4 OS-level Executor Isolation:
    // Separate sensor/trajectory subscriptions from the 50 Hz control timer into
    // independent MutuallyExclusive callback groups on a 2-thread MultiThreadedExecutor
    // so timer ticks can NEVER starve /body_pose, /cloud, or /n01/navigation/trajectory!
    sub_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = sub_cb_group_;

    display_ = create_publisher<nav_msgs::msg::Path>("/n01/navigation/path", rclcpp::QoS(1).reliable().transient_local());
    cmd_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    status_ = create_publisher<std_msgs::msg::String>("/n01/navigation/execution_status", 10);
    progress_ = create_publisher<Progress>("/n01/navigation/progress", 10);
    reached_ = create_publisher<geometry_msgs::msg::PointStamped>("/n01/navigation/goal_reached", 10);
    replan_ = create_publisher<std_msgs::msg::Bool>("/n01/navigation/replan", 10);
    global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/planning/global_path", rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::Path::ConstSharedPtr m) {
          std::vector<std::array<double, 2>> guide;
          if (m && m->poses.size() >= 2) {
            guide.reserve(m->poses.size());
            for (const auto& ps : m->poses) {
              const double gx = ps.pose.position.x, gy = ps.pose.position.y;
              if (std::isfinite(gx) && std::isfinite(gy)) guide.push_back({gx, gy});
            }
          }
          std::lock_guard<std::mutex> lk(state_mtx_);
          global_guide_ = std::move(guide);
        },
        sub_opts);
    dynamic_tracks_sub_ = create_subscription<std_msgs::msg::String>(
        "/n01/live_navigation/dynamic_obstacle_status", 10,
        [this](std_msgs::msg::String::ConstSharedPtr m) {
          std::vector<navigation::DynamicObstacleTrack> tracks;
          bool parsed = false;
          if (m && !m->data.empty()) {
            try {
              const auto j = Json::parse(m->data);
              if (j.contains("tracks") && j["tracks"].is_array()) {
                for (const auto& t : j["tracks"]) {
                  if (!t.value("velocity_valid", false)) continue;
                  if (t.value("track_age_s", 10.0) > 0.35) continue;
                  if (!t.contains("centroid_map") || !t.contains("velocity_map_mps")) continue;
                  const auto& cen = t["centroid_map"];
                  const auto& vel = t["velocity_map_mps"];
                  if (!cen.is_array() || cen.size() < 2 || !vel.is_array() || vel.size() < 2) continue;
                  const double cx = cen[0].get<double>();
                  const double cy = cen[1].get<double>();
                  const double vx = vel[0].get<double>();
                  const double vy = vel[1].get<double>();
                  const double spd = std::hypot(vx, vy);
                  if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(spd)) continue;
                  if (t.value("points", 10) < 6) continue;
                  if (spd < 0.20 || spd > 2.50) continue;
                  double radius = 0.28;
                  if (t.contains("minimum_map") && t.contains("maximum_map") &&
                      t["minimum_map"].is_array() && t["minimum_map"].size() >= 2 &&
                      t["maximum_map"].is_array() && t["maximum_map"].size() >= 2) {
                    const double wx = t["maximum_map"][0].get<double>() - t["minimum_map"][0].get<double>();
                    const double wy = t["maximum_map"][1].get<double>() - t["minimum_map"][1].get<double>();
                    radius = std::clamp(0.5 * std::hypot(wx, wy), 0.16, 0.65);
                  }
                  tracks.push_back({cx, cy, vx, vy, radius, t.value("id", int64_t{-1})});
                }
                parsed = true;
              }
            } catch (...) {
            }
          }
          std::lock_guard<std::mutex> lk(state_mtx_);
          const double now_t = steady();
          const double dt_msg = dynamic_tracks_rx_ > 0. ? std::clamp(now_t - dynamic_tracks_rx_, 0.0, 0.35) : 0.0;
          // Establish motion above 0.30 m/s. Keep an established track through
          // brief speed dips as the visible part of its body changes.
          tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [&](const auto& track) {
            if (std::hypot(track.vx, track.vy) >= 0.30) return false;
            return track.id < 0 || now_t - dynamic_tracks_rx_ > 0.8 ||
                   std::none_of(dynamic_tracks_.begin(), dynamic_tracks_.end(), [&](const auto& prev) {
                     return prev.id == track.id;
                   });
          }), tracks.end());
          for (const auto& tr : tracks) {
            if (tr.id >= 0) dynamic_track_seen_s_[tr.id] = now_t;
          }
          // Coast recently established moving tracks up to 0.45 s across single-frame
          // LiDAR / velocity_valid dropouts so an active oncoming sidestep never suffers
          // a 1-tick 0.40 -> 0.10 m/s speed cliff.
          for (const auto& prev : dynamic_tracks_) {
            if (prev.id < 0 || std::hypot(prev.vx, prev.vy) < 0.30) continue;
            const auto it = dynamic_track_seen_s_.find(prev.id);
            if (it == dynamic_track_seen_s_.end() || now_t - it->second > 0.45) continue;
            const bool present = std::any_of(tracks.begin(), tracks.end(), [&](const auto& cur) {
              return cur.id == prev.id;
            });
            if (!present) {
              auto coasted = prev;
              coasted.x += coasted.vx * dt_msg;
              coasted.y += coasted.vy * dt_msg;
              tracks.push_back(coasted);
            }
          }
          for (auto it = dynamic_track_seen_s_.begin(); it != dynamic_track_seen_s_.end();) {
            if (now_t - it->second > 1.0) it = dynamic_track_seen_s_.erase(it);
            else ++it;
          }
          dynamic_tracks_ = std::move(tracks);
          if (parsed) dynamic_tracks_rx_ = now_t;
        },
        sub_opts);
    // Phase 4.6 + 4.6.4 Dual-Stream Fast Reactive Front-End (<50 ms latency, lock-free build):
    // Directly subscribes to de-skewed map-frame /cloud, crops to 3.2 m around the robot
    // above the fitted ground plane with ego-body self-filtering, and builds a lightweight
    // near-field SceneSnapshot WITHOUT holding state_mtx_.
    fast_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/cloud", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          if (!m) return;
          const std::string& fid = m->header.frame_id;
          if (fid != "map" && fid != "/map") return;
          if (m->point_step < 12 || m->data.empty()) return;
          double px = 0., py = 0., pyaw = 0., gx = 0., gy = 0., gz = 0., env_m = 0.03;
          std::vector<std::array<double, 2>> hull;
          {
            std::lock_guard<std::mutex> lk(state_mtx_);
            if (!have_pose_ || !packet_ || !scene_snapshot_.valid() || packet_->ground_plane.size() < 3) return;
            px = x_; py = y_; pyaw = yaw_;
            gx = packet_->ground_plane[0];
            gy = packet_->ground_plane[1];
            gz = packet_->ground_plane[2];
            env_m = scene_snapshot_.environment_margin();
            hull = scene_snapshot_.hull();
          }
          int ox = -1, oy = -1, oz = -1;
          for (const auto& f : m->fields) {
            if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) continue;
            if (f.name == "x") ox = static_cast<int>(f.offset);
            else if (f.name == "y") oy = static_cast<int>(f.offset);
            else if (f.name == "z") oz = static_cast<int>(f.offset);
          }
          if (ox < 0 || oy < 0 || oz < 0) return;
          const size_t step = m->point_step;
          const size_t n_pts = m->data.size() / step;
          const double c = std::cos(pyaw), s = std::sin(pyaw);
          constexpr double kFastRangeSq = 3.2 * 3.2;
          constexpr double kSelfMargin = 0.06;
          constexpr double kCell = 0.05;
          std::vector<std::array<double, 2>> pts;
          pts.reserve(512);
          // Require >= 2 returns per 5 cm cell to reject isolated single-point floor/noise
          // flicker that would otherwise cause frame-to-frame steering twitching.
          std::unordered_map<uint64_t, uint8_t> cell_counts;
          cell_counts.reserve(512);
          const uint8_t* raw = m->data.data();
          for (size_t i = 0; i < n_pts; ++i) {
            float fx = 0.f, fy = 0.f, fz = 0.f;
            const uint8_t* ptr = raw + i * step;
            std::memcpy(&fx, ptr + ox, sizeof(float));
            std::memcpy(&fy, ptr + oy, sizeof(float));
            std::memcpy(&fz, ptr + oz, sizeof(float));
            if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) continue;
            const double dx = static_cast<double>(fx) - px;
            const double dy = static_cast<double>(fy) - py;
            if (dx * dx + dy * dy > kFastRangeSq) continue;
            // Extra +3 cm ground cushion on raw cloud prevents floor ripple false alarms.
            const double z_cut = gx * fx + gy * fy + gz + 0.03;
            if (fz <= z_cut || fz > z_cut + 1.10) continue;
            // Ego-body self-filter matching GridMap live_ego_filter_margin_ (0.06 m).
            const double bx = c * dx + s * dy;
            const double by = -s * dx + c * dy;
            if (navigation::hits(bx, by, hull, kSelfMargin)) continue;
            const int32_t ix = static_cast<int32_t>(std::floor(fx / kCell));
            const int32_t iy = static_cast<int32_t>(std::floor(fy / kCell));
            const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
                                 static_cast<uint32_t>(iy);
            auto& cnt = cell_counts[key];
            if (cnt >= 2) continue;
            ++cnt;
            if (cnt == 2) {
              pts.push_back({static_cast<double>(fx), static_cast<double>(fy)});
              if (pts.size() >= 800) break;
            }
          }
          navigation::SceneSnapshot tmp_fast;
          const std::array<double, 4> bounds{px - 5.0, py - 5.0, px + 5.0, py + 5.0};
          tmp_fast.build(hull, bounds, {px, py}, 4.5, env_m, pts, false, 0.10, {});
          std::lock_guard<std::mutex> lk(state_mtx_);
          fast_scene_ = std::move(tmp_fast);
          fast_scene_rx_ = steady();
        },
        sub_opts);
    own_gid_ = cmd_->get_gid();
    auto sensor = rclcpp::SensorDataQoS();
    observe_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", sensor, [this](geometry_msgs::msg::Twist::ConstSharedPtr, const rclcpp::MessageInfo& i) {
          const auto& g = i.get_rmw_message_info().publisher_gid;
          if (std::memcmp(g.data, own_gid_.data, RMW_GID_STORAGE_SIZE) != 0) {
            std::lock_guard<std::mutex> lk(state_mtx_);
            manual_ = true;
            last_manual_ = steady();
            v_ = w_ = 0.;
          }
        },
        sub_opts);
    pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/body_pose", sensor, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          auto p = m->pose.pose.position;
          auto q = m->pose.pose.orientation;
          double age = (now() - rclcpp::Time(m->header.stamp)).seconds();
          if (m->header.frame_id != "map" || m->child_frame_id != "base_link" ||
              !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
              age < -.1 || age > live_limit("feedback.pose_stamp_max_age_s"))
            return;
          double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
          if (!std::isfinite(norm) || std::abs(norm - 1.) > .02) return;
          std::lock_guard<std::mutex> lk(state_mtx_);
          x_ = p.x;
          y_ = p.y;
          z_ = p.z;
          yaw_ = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
          pose_rx_ = steady();
          pose_stamp_ = rclcpp::Time(m->header.stamp).nanoseconds();
          have_pose_ = true;
        },
        sub_opts);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(64).best_effort(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          double age = (now() - rclcpp::Time(m->header.stamp)).seconds();
          auto t = m->twist.twist;
          if (m->header.frame_id != "odom" || m->child_frame_id != "base_link" ||
              age < -.1 || age > live_limit("feedback.odom_max_age_s") ||
              !std::isfinite(t.linear.x) || !std::isfinite(t.linear.y) || !std::isfinite(t.angular.z))
            return;
          double speed = std::hypot(t.linear.x, t.linear.y);
          int64_t ns = rclcpp::Time(m->header.stamp).nanoseconds();
          std::lock_guard<std::mutex> lk(state_mtx_);
          if (ns <= odom_stamp_) return;
          if (odom_stamp_ && ns - odom_stamp_ <= 80000000)
            travel_ += (speed + measured_v_) * .5 * (ns - odom_stamp_) / 1e9;
          measured_v_ = speed;
          measured_forward_v_ = t.linear.x;
          measured_w_ = t.angular.z;
          odom_stamp_ = ns;
          odom_rx_ = steady();
        },
        sub_opts);
    joints_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", sensor, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
          const std::array<std::string, 4> names = {"fl_ankle_yaw", "fr_ankle_yaw", "rl_ankle_yaw", "rr_ankle_yaw"};
          double age = (now() - rclcpp::Time(m->header.stamp)).seconds();
          if (age < -.2 || age > live_limit("feedback.joints_max_age_s")) return;
          std::lock_guard<std::mutex> lk(state_mtx_);
          for (size_t i = 0; i < m->name.size() && i < m->position.size(); i++) {
            if (!std::isfinite(m->position[i])) continue;
            for (size_t j = 0; j < 4; j++)
              if (m->name[i] == names[j]) {
                int64_t stamp = rclcpp::Time(m->header.stamp).nanoseconds();
                if (stamp <= joint_stamp_[j]) continue;
                double rate = std::numeric_limits<double>::quiet_NaN();
                if (i < m->velocity.size() && std::isfinite(m->velocity[i]))
                  rate = m->velocity[i];
                else if (joint_stamp_[j] && stamp - joint_stamp_[j] <= 500000000)
                  rate = (m->position[i] - q_[j]) / ((stamp - joint_stamp_[j]) / 1e9);
                q_[j] = m->position[i];
                joint_stamp_[j] = stamp;
                if (std::isfinite(rate)) {
                  qd_[j] = rate;
                  joint_rx_[j] = steady();
                }
              }
            for (size_t h = 0; h < leg_home_names_.size(); h++)
              if (m->name[i] == leg_home_names_[h]) {
                leg_positions_[leg_home_names_[h]] = m->position[i];
                leg_rx_ = steady();
              }
          }
        },
        sub_opts);
    auto stopq = rclcpp::QoS(10).reliable().transient_local();
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/estop", stopq, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          estop_ |= m->data;
        },
        sub_opts);
    dec_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/chassis_dec_stop/state", stopq, [this](std_msgs::msg::UInt8::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          dec_ = m->data;
        },
        sub_opts);
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/n01/navigation/enable", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          if (m->data && !enabled_ && !finished_ && steady() - last_manual_ > 1.) manual_ = false;
          enabled_ = m->data;
          if (!enabled_) v_ = w_ = 0.;
        },
        sub_opts);
    pause_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/n01/navigation/pause", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          paused_ = m->data;
          if (paused_) v_ = w_ = 0.;
        },
        sub_opts);
    speed_sub_ = create_subscription<std_msgs::msg::Float64>(
        "/n01/navigation/speed_limit", 10, [this](std_msgs::msg::Float64::ConstSharedPtr m) {
          const double value = m->data;
          if (std::isfinite(value)) {
            std::lock_guard<std::mutex> lk(state_mtx_);
            vmax_ = std::clamp(value, 0.0, kHardMaxLinearMps);
          }
        },
        sub_opts);
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/n01/live_navigation/goal_gated", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          uint64_t id = rclcpp::Time(m->header.stamp).nanoseconds();
          if (coordinate_fault_ || m->header.frame_id != "map" || id <= goal_) return;
          if (goal_ && !follow_updates_) {
            finished_ = true;
            transition_to("GOAL_CHANGED", steady());
            terminal_reason_ = "accepted_goal_changed";
            return;
          }
          goal_ = id;
          arrival_settle_policy_.reset();
          hold_ = false;
          start_aligned_ = false;
          curve_.reset();
          packet_.reset();
          arrived_ = false;
          finished_ = false;
          arrival_zone_ = false;
          arrival_since_ = 0.;
          execution_time_ = 0.;
          reset_obstruction_recovery();
          last_blocked_reason_.clear();
          adopt_next_valid_curve_ = false;
        },
        sub_opts);
    health_sub_ = create_subscription<std_msgs::msg::String>(
        "/n01/live_navigation/system_health", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
          Json parsed;
          try {
            parsed = Json::parse(m->data);
          } catch (...) {
            parsed = Json();
          }
          std::lock_guard<std::mutex> lk(state_mtx_);
          health_ = std::move(parsed);
          health_rx_ = steady();
        },
        sub_opts);
    trajectory_sub_ = create_subscription<Packet>(
        "/n01/navigation/trajectory", 10, [this](Packet::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(state_mtx_);
          receive(m);
        },
        sub_opts);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { tick(); }, timer_cb_group_);
  }

  void request_replan() {
    // Never silence replanning during corridor clearance wait; keep 2 Hz throttle.
    if (steady() - replan_at_ <= .5) return;
    publish_replan();
  }

  void publish_replan() {
    std_msgs::msg::Bool request;
    request.data = true;
    replan_->publish(request);
    replan_at_ = steady();
  }

  void reset_obstruction_recovery() {
    pivot_dir_ = 0;
    pivot_entry_yaw_ = 0.;
    last_pivot_exit_s_ = -100.;
    last_pivot_exit_xy_ = {0., 0.};
    last_pivot_dir_ = 0;
    approach_pivot_target_yaw_.reset();
    recovery_policy_.reset();
    corridor_gate_.reset();
    reverse_attempts_ = 0;
    anti_lock_resets_ = 0;
    reverse_active_ = false;
    rear_look_active_ = false;
    rear_look_dir_ = 0;
    rear_look_dwell_since_ = 0.;
    reverse_progress_anchor_.reset();
    reverse_cooldown_until_ = 0.;
    blocked_since_s_ = 0.;
    forward_detour_until_s_ = 0.;
    has_last_reverse_hit_ = false;
    waiting_for_corridor_clearance_ = false;
    clear_scene_frames_ = 0;
    clearance_candidate_.reset();
    forward_clearance_rejection_.reset();
    braking_comparison_.reset();
    safety_hold_reason_.clear();
    last_oncoming_threat_s_ = 0.;
    safety_hold_revision_ = -1;
  }

  double choose_reverse_distance(double now_s) {
    if (!packet_) return 0.;
    const double max_dist = std::min(reverse_distance_, 1.50);
    const bool use_fast = fast_scene_.valid() && (now_s - fast_scene_rx_ <= 0.35);
    double best_score = 1e9, best_dist = 0.;
    // Walk recent history backwards and evaluate candidate reverse endpoints.
    // Use clear_for_reverse() along the retreat so a human already standing close to
    // the front nose never causes a premature break at step 1, while still requiring
    // the chosen stop endpoint itself to be 100% clear().
    if (history_.size() >= 4) {
      double accum = 0.;
      HistoryPose prev = history_.back();
      int evaluated = 0;
      for (auto it = history_.rbegin() + 1; it != history_.rend(); ++it) {
        accum += std::hypot(it->x - prev.x, it->y - prev.y);
        prev = *it;
        if (accum > max_dist) break;
        const double cx = it->x, cy = it->y, cyaw = it->yaw;
        if (!scene_snapshot_.clear_for_reverse(cx, cy, cyaw, accum, 0.) ||
            (use_fast && !fast_scene_.clear_for_reverse(cx, cy, cyaw, accum, 0.))) {
          break;
        }
        if (accum < .15) continue;
        if (++evaluated > 16) break;
        if (!clear(cx, cy, cyaw, 0.) || (use_fast && !fast_scene_.clear(cx, cy, cyaw, 0.))) continue;
        // Coarse forward feasibility from this reverse endpoint in its heading.
        bool fwd_ok = true;
        for (double f = .05; f <= .45; f += .05) {
          const double fx = cx + f * std::cos(cyaw), fy = cy + f * std::sin(cyaw);
          if (!clear(fx, fy, cyaw, 0.) || (use_fast && !fast_scene_.clear(fx, fy, cyaw, 0.))) {
            fwd_ok = false; break;
          }
        }
        // Prefer a single clean ~0.35 m retreat that actually buys turning room
        // for a 4WS S-curve bypass instead of 3 jerky 0.16 m mini-reverses.
        const double ideal_dist = std::min(max_dist, 0.35);
        const double dist_pen = std::abs(accum - ideal_dist) + (accum < 0.25 ? 0.30 : 0.0);
        const double score = dist_pen + (fwd_ok ? 0. : 2.0) + .02 * std::abs(cyaw - yaw_);
        if (score < best_score) { best_score = score; best_dist = accum; }
      }
    }
    // Straight-back fallback when history is too short (e.g. obstacle appeared
    // immediately after start or pivot) and rear space is observed clear.
    if (best_dist <= .05 && scene_snapshot_.valid() &&
        (history_reverse_safe(now_s) || scene_snapshot_.has_observed_free())) {
      double clear_back = 0.;
      for (double d = .05; d <= max_dist + 1e-6; d += .05) {
        const double bx = x_ - d * std::cos(yaw_);
        const double by = y_ - d * std::sin(yaw_);
        if (!scene_snapshot_.clear_for_reverse(bx, by, yaw_, d, 0.) ||
            (use_fast && !fast_scene_.clear_for_reverse(bx, by, yaw_, d, 0.))) {
          break;
        }
        if (clear(bx, by, yaw_, 0.) && (!use_fast || fast_scene_.clear(bx, by, yaw_, 0.))) {
          clear_back = d;
        }
      }
      if (clear_back >= .15) best_dist = std::min(clear_back, std::min(max_dist, .38));
    }
    return best_dist;
  }

  void begin_reverse_recovery(double now_s) {
    corridor_gate_.reset();
    waiting_for_corridor_clearance_ = false;
    rear_look_active_ = false;
    reverse_target_dist_ = choose_reverse_distance(now_s);
    if (reverse_target_dist_ <= .05) {
      // Do NOT consume reverse quota or latch has_last_reverse_hit_ when no
      // reverse motion actually starts; otherwise future recoveries deadlock.
      state_ = "WAITING_FOR_REPLAN";
      physical_reason_ = "reverse_not_beneficial";
      request_replan();
      return;
    }
    if (!reverse_progress_anchor_) reverse_progress_anchor_ = HistoryPose{x_, y_, yaw_, now_s};
    recovery_policy_.record_reverse_started(x_, y_, yaw_, now_s);
    if (forward_clearance_rejection_) {
      last_reverse_hit_x_ = forward_clearance_rejection_->clearance.hit[0];
      last_reverse_hit_y_ = forward_clearance_rejection_->clearance.hit[1];
      last_reverse_hit_s_ = now_s;
      has_last_reverse_hit_ = true;
    }
    reverse_attempts_ = recovery_policy_.total_attempts();
    reverse_active_ = true;
    reverse_replan_pending_ = false;
    reverse_start_x_ = x_;
    reverse_start_y_ = y_;
    reverse_start_s_ = now_s;
    blocked_since_s_ = 0.;
    forward_detour_until_s_ = 0.;
    state_ = "REVERSING";
  }

  void begin_rear_look_scan(double target_yaw, int dir, double now_s) {
    recovery_policy_.record_rear_look_started(now_s);
    corridor_gate_.reset();
    waiting_for_corridor_clearance_ = false;
    reverse_active_ = false;
    rear_look_active_ = true;
    ++rear_look_attempts_;
    rear_look_target_yaw_ = target_yaw;
    rear_look_dir_ = dir;
    rear_look_start_s_ = now_s;
    rear_look_dwell_since_ = 0.;
    blocked_since_s_ = 0.;
    forward_detour_until_s_ = 0.;
    state_ = "REAR_LOOK_SCAN";
  }

  struct ClearanceCandidate {
    double x, y, yaw;
    int turn_direction;
  };

  void reset_clearance_confirmation() {
    clearance_candidate_.reset();
    clear_scene_frames_ = 0;
    clear_scene_stamp_ = packet_ ? rclcpp::Time(packet_->scene_stamp).nanoseconds() : 0;
    clear_scan_stamp_ = packet_ ? rclcpp::Time(packet_->rotation_stamp).nanoseconds() : 0;
  }

  bool forward_clearance_confirmed(double v, double w, double now_s) {
    (void)v;
    (void)w;
    constexpr double settle_s = .20;
    const int64_t scene_stamp = rclcpp::Time(packet_->scene_stamp).nanoseconds();
    const int64_t scan_stamp = rclcpp::Time(packet_->rotation_stamp).nanoseconds();
    const double scan_age = (now() - rclcpp::Time(packet_->rotation_stamp)).seconds();
    if (!packet_->rotation_observed || scan_age < -.1 || scan_age > live_limit("feedback.scene_max_age_s")) {
      reset_clearance_confirmation();
      return false;
    }
    // Phase 4.6.3: Do NOT reset confirmation on minor planner curve-yaw jitter while
    // can_resume == true! Both scene_snapshot_ and <50 ms fast_scene_ already passed
    // full braking-horizon verification; hold cleanly for 0.20 s of continuous clear
    // ticks on fresh perception and resume immediately.
    if (clear_scene_frames_ == 0) {
      clear_since_s_ = now_s;
      first_clear_scene_stamp_ = scene_stamp;
      first_clear_scan_stamp_ = scan_stamp;
      clear_scene_frames_ = 1;
      clear_scene_stamp_ = scene_stamp;
      clear_scan_stamp_ = scan_stamp;
    } else if (scene_stamp > clear_scene_stamp_ || scan_stamp > clear_scan_stamp_) {
      ++clear_scene_frames_;
      clear_scene_stamp_ = std::max(clear_scene_stamp_, scene_stamp);
      clear_scan_stamp_ = std::max(clear_scan_stamp_, scan_stamp);
    }
    const bool fast_fresh = fast_scene_.valid() && (now_s - fast_scene_rx_ <= 0.35);
    return (now_s - clear_since_s_ >= settle_s) && (fast_fresh || clear_scene_frames_ >= 2);
  }

  bool validate_packet(const Packet& m, const std::function<void(const char*)>& rejected) {
    if (m.map_id.empty()) { rejected("packet_map_id_missing"); return false; }
    if (m.header.frame_id != "map" || m.goal_id == 0 ||
        m.spline.goal_id != m.goal_id || m.revision != m.spline.traj_id) {
      rejected("packet_goal_frame_or_revision_mismatch");
      return false;
    }
    if (!m.scene_valid) { rejected("packet_scene_inputs_not_ready"); return false; }
    const double age = (now() - rclcpp::Time(m.header.stamp)).seconds();
    const double scene_age = (now() - rclcpp::Time(m.scene_stamp)).seconds();
    if (age < -.1 || age > live_limit("feedback.scene_max_age_s") ||
        scene_age < -.1 || scene_age > live_limit("feedback.scene_max_age_s")) {
      rejected("packet_or_scene_stale");
      return false;
    }
    if (expected_ && std::hypot(m.goal.x - expected_x_, m.goal.y - expected_y_) > .12) {
      rejected("packet_expected_goal_mismatch");
      return false;
    }
    if (expected_yaw_enabled_ && std::abs(wrap(m.goal_yaw - expected_yaw_)) > expected_yaw_tol_) {
      rejected("packet_expected_goal_yaw_mismatch");
      return false;
    }
    if (goal_ && m.goal_id < goal_) return false;
    if (goal_ && m.goal_id != goal_ && !follow_updates_) {
      finished_ = true;
      transition_to("GOAL_CHANGED", steady());
      terminal_reason_ = "accepted_goal_changed";
      return false;
    }
    if (m.chassis_geometry.size() != 9 || m.footprint.size() < 3 ||
        m.footprint.size() > 256 || m.obstacles.width > 120000) {
      rejected("packet_geometry_or_scene_size_invalid");
      return false;
    }
    for (auto p : m.chassis_geometry) if (!std::isfinite(p)) return false;
    const auto& g = m.chassis_geometry;
    if (g[0] <= 0 || g[1] <= 0 || g[2] <= 0 || g[3] < 0 || g[4] <= 0 ||
        g[5] <= 0 || g[6] <= 0 || g[7] <= 0 || g[7] > 3.141593 || g[8] < 0)
      return false;
    for (auto p : m.footprint) if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;

    const auto check_xyz_cloud = [](const sensor_msgs::msg::PointCloud2& cloud, size_t max_w) {
      if (cloud.header.frame_id != "map" || cloud.height != 1 || cloud.width > max_w ||
          cloud.point_step != 12 || cloud.is_bigendian ||
          cloud.row_step != cloud.width * 12 || cloud.data.size() != size_t(cloud.row_step) ||
          cloud.fields.size() != 3)
        return false;
      const std::array<std::string, 3> names = {"x", "y", "z"};
      for (int i = 0; i < 3; i++)
        if (cloud.fields[i].name != names[i] || cloud.fields[i].offset != unsigned(i * 4) ||
            cloud.fields[i].datatype != 7 || cloud.fields[i].count != 1)
          return false;
      for (size_t i = 0; i < cloud.data.size(); i += 4) {
        float val;
        std::memcpy(&val, &cloud.data[i], 4);
        if (!std::isfinite(val) || std::abs(val) > 1e6) return false;
      }
      return true;
    };

    if (!check_xyz_cloud(m.obstacles, 120000)) return false;
    for (auto p : m.window_bounds) if (!std::isfinite(p)) return false;
    if (m.require_observed_space) {
      if (!std::isfinite(m.observed_resolution) || m.observed_resolution < .04 || m.observed_resolution > .2 ||
          !check_xyz_cloud(m.observed_free, 200000))
        return false;
      double free_age = (now() - rclcpp::Time(m.observed_free.header.stamp)).seconds();
      if (free_age < -.1 || free_age > live_limit("feedback.observed_space_max_age_s")) {
        rejected("observed_space_stale");
        return false;
      }
    }
    if (m.window_bounds[2] <= m.window_bounds[0] || m.window_bounds[3] <= m.window_bounds[1]) return false;
    if (!std::isfinite(m.scene_radius) || m.scene_radius <= 0 || m.scene_radius > 12.) return false;
    if (!std::isfinite(m.max_steering_rate) || !std::isfinite(m.max_wheel_rate) ||
        m.max_steering_rate <= 0 || m.max_wheel_rate <= 0)
      return false;
    if (m.max_speed <= 0 || m.max_accel <= 0 || !std::isfinite(m.max_accel) ||
        !std::isfinite(m.environment_margin) || !std::isfinite(m.goal.x) || !std::isfinite(m.goal.y) ||
        !std::isfinite(m.scene_center.x) || !std::isfinite(m.scene_center.y) ||
        !std::isfinite(m.max_speed) || !std::isfinite(m.goal_yaw) ||
        m.environment_margin < 0 || m.environment_margin > .1)
      return false;
    return true;
  }

  double keep_curve_remaining_m() const {
    return std::clamp((vmax_ * vmax_) / (2.0 * std::max(0.05, accel_)) + 0.25, 0.35, 1.20);
  }

  double pivot_commit_hysteresis_s() const {
    return std::clamp((0.5 * M_PI) / std::max(0.15, wmax_), 2.5, 6.0);
  }

  void receive(Packet::ConstSharedPtr m) {
    if (goal_ && m->goal_id < goal_) return;
    auto rejected = [&](const char* code) {
      packet_rejection_ = {
          {"reason", code},
          {"goal_id", m->goal_id},
          {"revision", m->revision},
          {"source_reason", m->reason},
          {"scene_valid", m->scene_valid},
          {"frame", m->header.frame_id},
          {"scene_age_s", (now() - rclcpp::Time(m->scene_stamp)).seconds()},
          {"packet_age_s", (now() - rclcpp::Time(m->header.stamp)).seconds()},
          {"scene_limit_s", live_limit("feedback.scene_max_age_s")},
      };
    };
    if (!validate_packet(*m, rejected)) return;
    if (!map_id_.empty() && m->map_id != map_id_) {
      coordinate_fault_ = true;
      finished_ = true;
      transition_to("FAILED", steady());
      terminal_reason_ = "map_or_coordinate_model_changed";
      return;
    }
    packet_rejection_ = Json::object();
    map_id_ = m->map_id;
    if (!goal_ || m->goal_id != goal_) {
      goal_ = m->goal_id;
      arrival_settle_policy_.reset();
      hold_ = false;
      last_valid_trajectory_rx_ = 0.;
      last_valid_trajectory_stamp_ = 0;
      last_new_revision_rx_ = 0.;
      last_trajectory_response_rx_ = 0.;
      last_trajectory_response_stamp_ = 0;
      curve_.reset();
      arrived_ = finished_ = false;
      arrival_zone_ = false;
      execution_time_ = 0.;
      reset_obstruction_recovery();
      last_blocked_reason_.clear();
      start_aligned_ = false;
      adopt_next_valid_curve_ = false;
      // Reset per-mission local avoidance / dynamic tracking state so a
      // committed dodge side from a previous goal never leaks across goals.
      lattice_planner_.reset();
      lattice_cache_valid_ = false;
      lattice_cache_at_ = 0.;
      lattice_active_since_ = 0.;
      planned_clear_since_s_ = 0.;
      dynamic_tracks_.clear();
      dynamic_track_seen_s_.clear();
      dynamic_tracks_rx_ = -100.;
      last_oncoming_threat_s_ = 0.;
      last_speed_cap_s_ = -100.;
      smooth_4ws_.invalidate();
    }
    const int64_t response_stamp = rclcpp::Time(m->header.stamp).nanoseconds();
    if (response_stamp > last_trajectory_response_stamp_) {
      last_trajectory_response_stamp_ = response_stamp;
      last_trajectory_response_rx_ = steady();
    }
    if (!m->valid) {
      // A rejected replacement candidate (m->revision != revision_) must refresh
      // the live scene without revoking a still-valid held trajectory mid-cruise.
      if (!curve_ || m->revision == revision_) {
        latest_packet_valid_ = false;
      }
      adopt_scene(m);
      packet_rx_ = steady();
      request_replan();
      return;
    }
    const auto acknowledge_response = [&]() {
      const int64_t stamp = rclcpp::Time(m->header.stamp).nanoseconds();
      if (stamp > last_valid_trajectory_stamp_) {
        last_valid_trajectory_stamp_ = stamp;
        last_valid_trajectory_rx_ = steady();
      }
    };
    latest_packet_valid_ = true;
    if (m->hold_position) {
      if (!have_pose_ || std::hypot(m->goal.x - x_, m->goal.y - y_) > final_approach_radius_ + .05) return;
      adopt_scene(m);
      packet_rx_ = steady();
      acknowledge_response();
      hold_ = true;
      if (m->revision != revision_) {
      last_new_revision_rx_ = steady();
    }
    revision_ = m->revision;
      admitted_speed_ = m->max_speed;
      return;
    }
    hold_ = false;
    if (curve_ && m->revision < revision_) return;
    auto candidate = std::make_shared<navigation::Curve>();
    if (curve_ && m->revision == revision_) {
      if (m->spline.knots != curve_->knots || m->spline.pos_pts.size() != curve_->control.size()) return;
      for (size_t i = 0; i < curve_->control.size(); i++)
        if (m->spline.pos_pts[i].x != curve_->control[i][0] ||
            m->spline.pos_pts[i].y != curve_->control[i][1] ||
            m->spline.pos_pts[i].z != curve_->control[i][2])
          return;
      adopt_scene(m);
      admitted_speed_ = m->max_speed;
      packet_rx_ = steady();
      acknowledge_response();
      return;
    }
    try {
      candidate->degree = m->spline.order;
      candidate->knots = m->spline.knots;
      for (auto p : m->spline.pos_pts) candidate->control.push_back({p.x, p.y, p.z});
      candidate->build();
    } catch (...) {
      return;
    }
    adopt_scene(m);

    const bool actively_blocked =
        (state_ == "WAITING_FOR_REPLAN" || state_ == "SAFETY_HOLD" ||
         state_ == "REVERSING" || state_ == "REAR_LOOK_SCAN");
    const bool cur_ahead_clear = curve_ && have_pose_ &&
        curve_->length - progress_s_ > keep_curve_remaining_m() &&
        clear_curve(*curve_, progress_s_, std::min(curve_->length, progress_s_ + kTune.keep_curve_clear_lookahead_m),
                    kTune.keep_curve_extra_margin_m);
    const bool pivoting_now = (state_ == "ROTATING" || state_ == "ALIGN" || state_ == "SETTLING");
    const bool committing = pivoting_now && curve_ && have_pose_ && pivot_dir_ != 0 &&
        (cur_ahead_clear || (state_since_ > 0. && steady() - state_since_ < pivot_commit_hysteresis_s()));
    const bool just_pivoted = !actively_blocked && cur_ahead_clear && last_pivot_dir_ != 0 &&
        steady() - last_pivot_exit_s_ < 4.0 &&
        std::hypot(x_ - last_pivot_exit_xy_[0], y_ - last_pivot_exit_xy_[1]) < 0.50;
    if (committing || just_pivoted) {
      const double cs = candidate->nearest(x_, y_);
      const auto cl = candidate->at(std::min(candidate->length, cs + kTune.pivot_chord_lookahead_m));
      const double cand_yaw =
          (std::hypot(cl.x - x_, cl.y - y_) >= kTune.pivot_chord_min_dist_m)
              ? std::atan2(cl.y - y_, cl.x - x_)
              : candidate->at(cs).yaw;
      const double cand_err = wrap(cand_yaw - yaw_);
      if ((committing && cand_err * pivot_dir_ < 0. && std::abs(cand_err) > kTune.pivot_flip_reject_rad) ||
          (just_pivoted && cand_err * last_pivot_dir_ < 0. && std::abs(cand_err) > 0.65)) {
        packet_rx_ = steady();
        acknowledge_response();
        return;
      }
    }
    bool old_curve_misaligned = false;
    if (curve_ && have_pose_) {
      const double cur_s = curve_->nearest(x_, y_);
      const auto cur_pt = curve_->at(cur_s);
      const double lat_err = std::hypot(cur_pt.x - x_, cur_pt.y - y_);
      const double yaw_err_cur = std::abs(wrap(cur_pt.yaw - yaw_));
      old_curve_misaligned = (lat_err > 0.25 || yaw_err_cur > 0.75);
    }
    if (!actively_blocked && !adopt_next_valid_curve_ && !old_curve_misaligned && cur_ahead_clear) {
      // A local speed restriction can outlive its reviewed prefix on a long held
      // curve. Recover only by adopting a faster, continuous replacement.
      const auto can_recover_cruise = [&]() {
        const double cruise_floor = std::min(vmax_, min_moving_speed_);
        const double cur_eff = std::min(vmax_, admitted_speed_);
        const double cand_eff = std::min(vmax_, m->max_speed);
        const double effective_cur = (vmax_ > min_moving_speed_ + 0.01) ? std::max(cur_eff, cruise_floor) : cur_eff;
        const double min_gain = std::min(0.04, std::max(0.005, 0.25 * (vmax_ - effective_cur)));
        if (state_ != "MOVING" || cand_eff <= effective_cur + min_gain) return false;
        const double s = candidate->nearest(x_, y_);
        const auto start = candidate->at(s);
        return candidate->length - s > keep_curve_remaining_m() &&
               std::hypot(start.x - x_, start.y - y_) <= .10 &&
               std::abs(wrap(start.yaw - yaw_)) <= .35 &&
               clear_curve(*candidate, s, std::min(candidate->length, s + kTune.keep_curve_clear_lookahead_m),
                           kTune.keep_curve_extra_margin_m);
      };
      if (!can_recover_cruise()) {
        packet_rx_ = steady();
        acknowledge_response();
        return;
      }
    }
    if (have_pose_) {
      double s = candidate->nearest(x_, y_);
      auto p = candidate->at(s);
      if (std::hypot(p.x - x_, p.y - y_) > kTune.candidate_max_offset_m) {
        packet_rx_ = steady();
        request_replan();
        return;
      }
      progress_s_ = s;
    } else {
      progress_s_ = 0.;
    }
    curve_ = candidate;
    lattice_cache_valid_ = false;
    // Phase 4.6.2: NEVER reset forward_detour_until_s_ here on incoming replan packets!
    // Otherwise 2 Hz replans reset & re-arm the 1.5 s reverse timer every 0.5 s forever,
    // locking out reverse recovery when a person stands right in front of the robot.
    if (!waiting_for_corridor_clearance_ && state_ == "MOVING") {
      forward_detour_until_s_ = 0.;
    }
    if (m->revision != revision_) {
      last_new_revision_rx_ = steady();
    }
    revision_ = m->revision;
    reverse_replan_pending_ = false;
    admitted_speed_ = m->max_speed;
    adopt_next_valid_curve_ = false;
    packet_rx_ = steady();
    acknowledge_response();
    arrival_since_ = 0.;
  }

  double live_limit(const char* name) const { return get_parameter(name).as_double(); }

  bool fresh() {
    double t = steady();
    // Phase 4.6.4 Hard Real-Time Moving Pose-Freshness Watchdog:
    // While actively translating (|v_| > 0.02 m/s), never drive blind > 0.45 s without
    // a newly received /body_pose packet (even if feedback.pose_max_age_s is 3.0 s).
    const double eff_pose_rx_limit =
        (std::abs(v_) > 0.02) ? std::min(live_limit("feedback.pose_max_age_s"), 0.45)
                              : live_limit("feedback.pose_max_age_s");
    if (!have_pose_ || t - pose_rx_ > eff_pose_rx_limit ||
        (now().nanoseconds() - pose_stamp_) / 1e9 > live_limit("feedback.pose_stamp_max_age_s")) {
      feedback_reason_ = "control_pose_stale";
      return false;
    }
    if (t - odom_rx_ > live_limit("feedback.odom_max_age_s")) {
      feedback_reason_ = "chassis_twist_stale";
      return false;
    }
    for (double rx : joint_rx_)
      if (t - rx > live_limit("feedback.joints_max_age_s")) {
        feedback_reason_ = "wheel_feedback_stale";
        return false;
      }
    if (!packet_ || (!curve_ && !hold_)) {
      feedback_reason_ = packet_rejection_.value("reason", std::string("waiting_for_native_scan_trajectory"));
      return false;
    }
    if (!latest_packet_valid_) {
      feedback_reason_ = "latest_trajectory_invalid_or_scene_stale";
      return false;
    }
    if (t - packet_rx_ > live_limit("feedback.packet_max_age_s") ||
        (now() - rclcpp::Time(packet_->header.stamp)).seconds() > live_limit("feedback.scene_max_age_s") ||
        (now() - rclcpp::Time(packet_->scene_stamp)).seconds() > live_limit("feedback.scene_max_age_s")) {
      feedback_reason_ = "scene_or_admission_stale";
      return false;
    }
    if (packet_->require_observed_space &&
        (now() - rclcpp::Time(packet_->observed_free.header.stamp)).seconds() >
            live_limit("feedback.observed_space_max_age_s")) {
      feedback_reason_ = "observed_space_stale";
      return false;
    }
    feedback_reason_.clear();
    return true;
  }

  bool sensors_and_scene_fresh() const {
    const double t = steady();
    if (!have_pose_ || t - pose_rx_ > live_limit("feedback.pose_max_age_s") ||
        (now().nanoseconds() - pose_stamp_) / 1e9 > live_limit("feedback.pose_stamp_max_age_s"))
      return false;
    if (t - odom_rx_ > live_limit("feedback.odom_max_age_s")) return false;
    for (double rx : joint_rx_)
      if (t - rx > live_limit("feedback.joints_max_age_s")) return false;
    if (!packet_ || !scene_snapshot_.valid()) return false;
    if (t - packet_rx_ > live_limit("feedback.packet_max_age_s") ||
        (now() - rclcpp::Time(packet_->header.stamp)).seconds() > live_limit("feedback.scene_max_age_s") ||
        (now() - rclcpp::Time(packet_->scene_stamp)).seconds() > live_limit("feedback.scene_max_age_s"))
      return false;
    if (packet_->require_observed_space &&
        (now() - rclcpp::Time(packet_->observed_free.header.stamp)).seconds() >
            live_limit("feedback.observed_space_max_age_s"))
      return false;
    return true;
  }

  void adopt_scene(Packet::ConstSharedPtr p) {
    packet_ = p;
    if (!p) {
      scene_snapshot_.clear_snapshot();
      return;
    }
    const auto& g = p->chassis_geometry;
    auto& cfg = smooth_4ws_.cfg;
    cfg.wheel_base_x_m = g[1];
    cfg.max_curvature = navigation::max_ackermann_curvature(g[2], g[3]);
    // Small-angle 4WS steering rate is approximately (wheelbase / 2) * dkappa/dt.
    cfg.max_dkappa_dt = std::clamp(0.30 * (2.0 * p->max_steering_rate / std::max(0.2, g[1])), 0.80, 2.00);

    std::vector<std::array<double, 2>> hull;
    hull.reserve(p->footprint.size());
    for (const auto& pt : p->footprint) {
      hull.push_back({pt.x, pt.y});
    }
    std::vector<std::array<double, 2>> obs_xy;
    const auto& cloud = p->obstacles;
    obs_xy.reserve(cloud.data.size() / 12);
    for (size_t i = 0; i + 12 <= cloud.data.size(); i += 12) {
      float x, y;
      std::memcpy(&x, &cloud.data[i], 4);
      std::memcpy(&y, &cloud.data[i + 4], 4);
      obs_xy.push_back({double(x), double(y)});
    }
    std::vector<std::array<double, 2>> free_xy;
    if (p->require_observed_space) {
      free_xy.reserve(p->observed_free.data.size() / 12);
      for (size_t i = 0; i + 12 <= p->observed_free.data.size(); i += 12) {
        float x, y;
        std::memcpy(&x, &p->observed_free.data[i], 4);
        std::memcpy(&y, &p->observed_free.data[i + 4], 4);
        free_xy.push_back({double(x), double(y)});
      }
    }
    const std::array<double, 4> bounds = {
        p->window_bounds[0], p->window_bounds[1], p->window_bounds[2], p->window_bounds[3]};
    scene_snapshot_.build(hull, bounds, {p->scene_center.x, p->scene_center.y},
                          p->scene_radius, p->environment_margin, obs_xy,
                          p->require_observed_space, p->observed_resolution, free_xy);
  }

  using ClearanceFailure = navigation::ClearanceFailure;
  struct ForwardClearanceRejection {
    ClearanceFailure clearance;
    int64_t scene_stamp, revision;
    double command_speed, check_speed, yaw_rate;
  };

  bool clear(double x, double y, double yaw, double extra = 0., ClearanceFailure* failure = nullptr) const {
    return scene_snapshot_.clear(x, y, yaw, extra, failure);
  }

  struct BrakingComparison {
    int64_t scene_stamp;
    double initial_speed, yaw_rate, reaction_s, deceleration;
    std::optional<ClearanceFailure> failure;
    bool completed;
  };

  void compare_braking_sweep(const ForwardClearanceRejection& rejection, double now_s) {
    if (now_s - last_braking_comparison_s_ < .2 ||
        (braking_comparison_ && braking_comparison_->scene_stamp == rejection.scene_stamp))
      return;
    last_braking_comparison_s_ = now_s;
    constexpr double reaction_s = .6, step = .04;
    const double speed = std::max({measured_v_, v_, rejection.command_speed});
    const double yaw_rate =
        std::abs(measured_w_) > std::abs(rejection.yaw_rate) ? measured_w_ : rejection.yaw_rate;
    const double decel = std::min(accel_, packet_->max_accel);
    BrakingComparison result{rejection.scene_stamp, speed, yaw_rate, reaction_s, decel, std::nullopt, false};
    double x = x_, y = y_, yaw = yaw_;
    for (int i = 0; i <= 128; ++i) {
      ClearanceFailure failure;
      if (!clear(x, y, yaw, .01, &failure)) {
        result.failure = failure;
        result.completed = true;
        break;
      }
      const double t = i * step;
      const double current = std::max(0., speed - decel * std::max(0., t - reaction_s));
      if (t >= reaction_s && current == 0.) {
        result.completed = true;
        break;
      }
      const double next = std::max(0., speed - decel * std::max(0., t + step - reaction_s));
      const double ratio = speed > 1e-6 ? std::clamp((current + next) / 2. / speed, 0., 1.) : 0.;
      const double turn = yaw_rate * ratio * step;
      const double distance = (current + next) / 2. * step;
      x += distance * std::cos(yaw + turn / 2.);
      y += distance * std::sin(yaw + turn / 2.);
      yaw += turn;
    }
    braking_comparison_ = result;
  }

  bool clear_curve(const navigation::Curve& curve, double from, double to, double extra = 0.) {
    for (double s = from; s <= to + 1e-6; s += .04) {
      auto p = curve.at(s);
      if (!clear(p.x, p.y, p.yaw, extra)) return false;
    }
    return true;
  }

  bool sweep_delta(double d) {
    if (!packet_) return false;
    const double age = (now() - rclcpp::Time(packet_->rotation_stamp)).seconds();
    if (!packet_->rotation_observed || age < -.1 || age > live_limit("feedback.scene_max_age_s")) return false;
    int count = std::max(1, int(std::ceil(std::abs(d) / .035)));
    const double rho = scene_snapshot_.valid() ? scene_snapshot_.footprint_radius() : 0.;
    for (int i = 0; i <= count; i++)
      if (!clear(x_, y_, yaw_ + d * i / count, rho * std::abs(d) / count / 2)) return false;
    return true;
  }

  bool sweep(double target) {
    return sweep_delta(wrap(target - yaw_));
  }

  // Pick a safe in-place yaw that brings the rear ±15 deg LiDAR blind zone into
  // the forward field of view. Prefers facing directly behind (±180 deg), falling
  // back to ±90 deg or ±60 deg when obstacles tightly flank one side.
  bool select_safe_rear_look_yaw(double& target_yaw, int& dir) {
    static constexpr double kCandidateDeltas[] = {
        M_PI, -M_PI, M_PI / 2.0, -M_PI / 2.0, M_PI / 3.0, -M_PI / 3.0,
    };
    for (double d : kCandidateDeltas) {
      if (sweep_delta(d)) {
        target_yaw = wrap(yaw_ + d);
        dir = (d >= 0. ? 1 : -1);
        return true;
      }
    }
    return false;
  }

  bool model(double v, double w) {
    physical_reason_.clear();
    const auto& p = packet_->chassis_geometry;
    wheel_control::ChassisKinematics::ChassisConfig c{};
    c.wheel_radius = p[0];
    c.half_base_x = p[1] / 2;
    c.half_base_y = p[2] / 2;
    c.delta_y = p[3];
    c.max_linear_speed = p[4];
    c.max_angular_speed = p[5];
    c.spin_v_threshold = p[6];
    c.yaw_soft_limit_rad = p[7];
    c.steer_near_zero_bias = p[8];
    wheel_control::ChassisKinematics k(c);
    auto target = k.ComputeSteerTargets(v, 0., w, q_);
    auto drive = k.ComputeDriveFromSteer(v, 0., w, target);
    auto f = k.ComputeFeedbackVelocities(target, wheel_control::WheelArray{}, drive);
    const bool pure_pivot = (std::abs(v) < 1e-4 && std::abs(w) > 1e-4);
    const bool fk_ok = pure_pivot
                           ? (f.valid && std::abs(f.vx) <= .02 && std::abs(f.vy) <= .02 &&
                              (f.omega * w > 0.) && std::abs(f.omega) >= .5 * std::abs(w))
                           : (f.valid && std::abs(f.vx - v) <= std::max(1e-3, .05 * std::abs(v)) &&
                              std::abs(f.vy) <= .01 && std::abs(f.omega - w) <= std::max(1e-3, .15 * std::abs(w)));
    if (!fk_ok) {
      physical_reason_ = "native_ik_fk_twist_mismatch";
      return false;
    }
    double max_change = 0.;
    for (int j = 0; j < 4; j++) {
      const bool measured_out = std::abs(q_[j]) > p[7] + 1e-6;
      const bool target_out = std::abs(target[j]) > p[7] + 1e-6;
      const bool inward = !measured_out || std::abs(target[j]) < std::abs(q_[j]) - 1e-4;
      if (target_out || !inward || std::abs(drive[j]) > packet_->max_wheel_rate ||
          std::abs(qd_[j]) > packet_->max_steering_rate * 2.) {
        physical_reason_ = measured_out && !target_out ? "steering_angle_recovery_required"
                                                       : "live_wheel_angle_speed_or_steering_rate_limit";
        return false;
      }
      max_change = std::max(max_change, std::abs(target[j] - q_[j]));
    }
    double rate = 0.;
    for (double r : qd_) rate = std::max(rate, std::abs(r));
    last_steer_err_rad_ = max_change;
    steering_scale_ = rate > packet_->max_steering_rate
                          ? std::max(kTune.steering_scale_floor, packet_->max_steering_rate / rate)
                          : 1.0;
    return true;
  }

  bool model_limited(double v, double requested_w, double& out_w) {
    if (model(v, requested_w)) {
      out_w = requested_w;
      return true;
    }
    const double sign = requested_w < 0. ? -1. : 1.;
    const double mag = std::abs(requested_w);
    for (int i = 1; i <= 12; i++) {
      const double cand = sign * mag * (1. - double(i) / 12.);
      if (std::abs(cand) < 1e-4) break;
      if (model(v, cand)) {
        out_w = cand;
        return true;
      }
    }
    out_w = 0.;
    return false;
  }

  // Centralized state transition hook (Phase 4.6.11): guarantees every state exit
  // automatically cleans up its scoped local latches/timers so scattered branches
  // can never leave stale flags behind.
  void on_state_exit(const std::string& prev, const std::string& next) {
    if (prev == "FINAL_APPROACH" && next != "FINAL_APPROACH") {
      final_approach_active_ = false;
      final_approach_bad_since_ = 0.;
    }
    if ((prev == "MOVING" || prev == "FINAL_APPROACH") &&
        (next != "MOVING" && next != "FINAL_APPROACH")) {
      smooth_4ws_.invalidate();
    }
    if (prev == "MOVING" && next != "MOVING") {
      low_speed_since_ = 0.;
    }
    if (next == "ROTATING") pivot_entry_yaw_ = yaw_;
    if (prev == "ROTATING" && (next == "SETTLING" || next == "MOVING") &&
        pivot_dir_ != 0 && std::abs(wrap(yaw_ - pivot_entry_yaw_)) >= 0.45) {
      last_pivot_exit_s_ = steady();
      last_pivot_exit_xy_ = {x_, y_};
      last_pivot_dir_ = pivot_dir_;
    }
    if ((prev == "ALIGN" || prev == "ROTATING") &&
        (next != "ALIGN" && next != "ROTATING")) {
      pivot_dir_ = 0;
      approach_pivot_target_yaw_.reset();
    }
    if (prev == "VERIFYING_ARRIVAL" && next != "VERIFYING_ARRIVAL") {
      arrival_since_ = 0.;
      arrival_settle_policy_.reset();
    }
    if (prev == "SETTLING" && next != "SETTLING") {
      settle_since_ = 0.;
      settle_enter_s_ = 0.;
    }
    if (prev == "SAFETY_HOLD" && next != "SAFETY_HOLD") {
      safety_release_since_ = 0.;
    }
    if (prev == "REVERSING" && next != "REVERSING") {
      reverse_active_ = false;
    }
    if (prev == "REAR_LOOK_SCAN" && next != "REAR_LOOK_SCAN") {
      rear_look_active_ = false;
    }
  }

  void transition_to(const std::string& next_state, double now_s) {
    if (next_state != last_state_) {
      on_state_exit(last_state_, next_state);
      last_state_ = next_state;
      state_since_ = now_s;
    }
    state_ = next_state;
  }

  bool is_same_failed_hit(double now_s, double radius_m) const {
    return has_last_reverse_hit_ &&
           (now_s - last_reverse_hit_s_ <= 8.0) &&
           forward_clearance_rejection_ &&
           std::hypot(forward_clearance_rejection_->clearance.hit[0] - last_reverse_hit_x_,
                      forward_clearance_rejection_->clearance.hit[1] - last_reverse_hit_y_) < radius_m;
  }

  double effective_arrival_exit_radius() const {
    // Keep the pivot allowance through stationary confirmation after strict entry.
    if (arrival_zone_ && final_yaw_) return std::max(arrival_exit_radius_, 0.08);
    return arrival_exit_radius_;
  }

  bool measured_arrival(int64_t after) {
    if (!have_pose_ || !packet_ || pose_stamp_ <= after || odom_stamp_ <= after) return false;
    if (steady() - odom_rx_ > live_limit("feedback.odom_max_age_s")) return false;
    if (steady() - pose_rx_ > live_limit("feedback.pose_max_age_s")) return false;
    try {
      if (steady() - health_rx_ <= 3.0 && health_.contains("bridge")) {
        auto b = health_.at("bridge");
        if (b.contains("pose_prediction")) {
          auto p = b.at("pose_prediction");
          if (!p.at("fault").is_null() && p.at("fault") != false && p.at("fault") != "") return false;
        }
      }
    } catch (...) {
    }
    if (std::hypot(x_ - packet_->goal.x, y_ - packet_->goal.y) >= effective_arrival_exit_radius()) return false;
    const double yaw_confirm_tol = final_yaw_tolerance_ + kTune.arrival_yaw_hysteresis_rad;
    if (final_yaw_ && std::abs(wrap(yaw_ - packet_->goal_yaw)) > yaw_confirm_tol) return false;
    return true;
  }

  bool legs_home() const {
    if (!leg_gate_enabled_) return true;
    if (steady() - leg_rx_ > live_limit("feedback.joints_max_age_s")) return false;
    for (size_t i = 0; i < leg_home_names_.size(); i++) {
      auto it = leg_positions_.find(leg_home_names_[i]);
      if (it == leg_positions_.end() || !std::isfinite(it->second) ||
          std::abs(it->second - leg_home_positions_[i]) > leg_home_tolerance_)
        return false;
    }
    return true;
  }

  bool history_reverse_safe(double now_s) const {
    if (!reverse_use_history_ || history_.size() < 4) return false;
    const double c = std::cos(yaw_), s = std::sin(yaw_);
    int behind = 0;
    for (auto it = history_.rbegin(); it != history_.rend(); ++it) {
      if (now_s - it->t > reverse_history_age_s_) break;
      const double dx = it->x - x_, dy = it->y - y_;
      if (std::hypot(dx, dy) > reverse_distance_ + .25) continue;
      if (dx * c + dy * s < -.02) ++behind;
      if (behind >= 4) return true;
    }
    return false;
  }

  void record_history(double now_s) {
    if (!have_pose_) return;
    if (!history_.empty() && std::hypot(x_ - history_.back().x, y_ - history_.back().y) < .01) return;
    history_.push_back({x_, y_, yaw_, now_s});
    while (!history_.empty() &&
           (now_s - history_.front().t > 10. ||
            std::hypot(x_ - history_.front().x, y_ - history_.front().y) > 3.0))
      history_.pop_front();
  }

  // ---- Modular state handlers (extracted from monolithic tick()) ----

  void update_verifying_arrival(double began, double v_tol, double w_tol, std::string& reason) {
    state_ = "VERIFYING_ARRIVAL";
    const bool odom_stationary = began - odom_rx_ <= live_limit("feedback.odom_max_age_s") &&
                                 measured_v_ <= v_tol && std::abs(measured_w_) <= w_tol;
    const auto settle = arrival_settle_policy_.update(
        odom_stationary, x_, y_, yaw_, began, live_limit("arrival.confirm_s"));
    if (odom_stationary) {
      if (!arrival_since_) {
        arrival_since_ = began;
        arrival_stamp_ = now().nanoseconds();
      }
      if (settle.waiting_for_pose_convergence) {
        reason = "waiting_for_pose_convergence";
      }
      if (!settle.ready_to_arrive) return;
      if (!measured_arrival(arrival_stamp_)) {
        reason = "waiting_for_measured_arrival";
        return;
      }
      state_ = "ARRIVED";
      finished_ = arrived_ = true;
      arrival_settle_policy_.reset();
      geometry_msgs::msg::PointStamped gp;
      gp.header.stamp = now();
      gp.header.frame_id = "map";
      gp.point = packet_->goal;
      reached_->publish(gp);
    } else {
      arrival_since_ = 0.;
    }
  }

  void handle_safety_hold(bool ready, double stagnation_s, double now_s,
                          double& v, double& w, std::string& reason) {
    v = w = 0.;
    if (safety_hold_reason_ == "no_escape_route_operator" && last_trajectory_response_rx_ > 0. &&
        now_s - last_trajectory_response_rx_ >= watchdog_replan_s_) {
      reason = "replan_timeout";
      request_replan();
      return;
    }
    reason = stagnation_s >= kTune.stagnation_warn_s ? "stagnation_blocked_waiting_clearance" : safety_hold_reason_;
    const bool blockedish = is_obstruction_reason(physical_reason_) ||
                            is_obstruction_reason(last_blocked_reason_) ||
                            (scene_snapshot_.valid() && !clear(x_, y_, yaw_, 0.));
    const bool no_escape_latched = (safety_hold_reason_ == "no_escape_route_operator");
    const bool same_failed_hit = is_same_failed_hit(now_s, .35);
    if (!no_escape_latched && reverse_enabled_ && sensors_and_scene_fresh() && now_s >= forward_detour_until_s_ &&
        !same_failed_hit && recovery_policy_.can_reverse(now_s) && blockedish &&
        (history_reverse_safe(now_s) || scene_snapshot_.has_observed_free())) {
      begin_reverse_recovery(now_s);
      reason = "reverse_from_safety_hold";
      safety_hold_reason_.clear();
      safety_release_since_ = 0.;
    } else if (!no_escape_latched && reverse_enabled_ && sensors_and_scene_fresh() && legs_home() &&
               rear_look_attempts_ < 1 && recovery_policy_.can_rear_look(now_s) && blockedish) {
      double target_yaw = 0.;
      int dir = 1;
      if (select_safe_rear_look_yaw(target_yaw, dir)) {
        begin_rear_look_scan(target_yaw, dir, now_s);
        reason = "rear_look_from_safety_hold";
        safety_hold_reason_.clear();
        safety_release_since_ = 0.;
      } else {
        recovery_policy_.record_rear_look_completed(now_s, false);
        safety_release_since_ = 0.;
        request_replan();
      }
    } else if (ready && fresh() && latest_packet_valid_) {
      bool can_release = true;
      if (no_escape_latched) {
        // Release from a fully blocked corridor only when scan_planner produces a
        // genuinely new bypass revision OR the next meter (or remaining path) actually clears.
        const bool new_revision = (safety_hold_revision_ >= 0 && revision_ != safety_hold_revision_);
        bool forward_clear = false;
        if (!new_revision && curve_ && scene_snapshot_.valid()) {
          const double s0 = curve_->nearest(x_, y_);
          const double rem = std::max(0.0, curve_->length - s0);
          const auto* fast_p = (fast_scene_.valid() && (now_s - fast_scene_rx_ <= 0.35)) ? &fast_scene_ : nullptr;
          const auto pose_clear = [&](double x, double y, double yaw) {
            return clear(x, y, yaw, 0.02) && (!fast_p || fast_p->clear(x, y, yaw, 0.02));
          };
          if (rem > 0.02 || (std::hypot(packet_->goal.x - x_, packet_->goal.y - y_) <= final_approach_radius_ &&
                             pose_clear(x_, y_, yaw_))) {
            const double check_len = std::min(1.0, rem);
            for (double ds = 0.; ; ds = std::min(ds + 0.12, check_len)) {
              const auto cp = curve_->at(s0 + ds);
              if (!pose_clear(cp.x, cp.y, cp.yaw)) break;
              if (ds == check_len) {
                forward_clear = true;
                break;
              }
            }
          }
        }
        can_release = new_revision || forward_clear;
      }
      if (can_release) {
        if (!safety_release_since_)
          safety_release_since_ = now_s;
        else if (now_s - safety_release_since_ >= .25) {
          state_ = "MOVING";
          safety_release_since_ = 0.;
          safety_hold_reason_.clear();
          safety_hold_revision_ = -1;
          reason = "safety_hold_released";
          request_replan();
        }
      } else {
        safety_release_since_ = 0.;
        request_replan();
      }
    } else {
      safety_release_since_ = 0.;
      constexpr double kAntiLockEscapeS = 10.0;
      if (stagnation_s >= kAntiLockEscapeS && anti_lock_resets_ < 1 && sensors_and_scene_fresh()) {
        ++anti_lock_resets_;
        recovery_policy_.reset();
        has_last_reverse_hit_ = false;
        waiting_for_corridor_clearance_ = false;
        state_ = "WAITING_FOR_REPLAN";
        reason = "anti_lock_recovery_reset";
        safety_hold_reason_.clear();
        request_replan();
      } else if (stagnation_s >= kAntiLockEscapeS * 2.0 && sensors_and_scene_fresh() && blockedish) {
        state_ = "SAFETY_HOLD";
        safety_hold_reason_ = "no_escape_route_operator";
        safety_hold_revision_ = revision_;
        reason = "no_escape_route_operator";
      } else {
        request_replan();
      }
    }
  }

  void handle_reversing(bool can_pivot, double now_s, double& v, double& w, std::string& reason) {
    v = w = 0.;
    const double target_dist = reverse_target_dist_;
    const double travelled = std::hypot(x_ - reverse_start_x_, y_ - reverse_start_y_);
    const double elapsed = now_s - reverse_start_s_;
    bool safe = can_pivot && travelled < target_dist && elapsed < reverse_timeout_;
    double feasible = 0.;
    if (safe) {
      if (reverse_require_observed_ && !scene_snapshot_.has_observed_free() && !history_reverse_safe(now_s)) {
        safe = false;
        physical_reason_ = "reverse_rear_not_observed";
      }
      const double vrev = -std::min(reverse_speed_, std::max(.03, vmax_ * .5));
      if (safe && model_limited(vrev, 0., feasible)) {
        const bool use_fast_rev = fast_scene_.valid() && (now_s - fast_scene_rx_ <= 0.35);
        const double horizon = std::max(0.8, std::min(2.0, target_dist / std::max(0.08, std::abs(vrev))));
        double px = x_, py = y_;
        for (double t = 0; t <= horizon; t += kTune.arc_step_s) {
          const double backed_m = travelled + std::abs(vrev) * t;
          if (!scene_snapshot_.clear_for_reverse(px, py, yaw_, backed_m, 0.) ||
              (use_fast_rev && !fast_scene_.clear_for_reverse(px, py, yaw_, backed_m, 0.))) {
            safe = false;
            physical_reason_ = "reverse_rear_footprint_not_clear";
            break;
          }
          px += vrev * std::cos(yaw_) * kTune.arc_step_s;
          py += vrev * std::sin(yaw_) * kTune.arc_step_s;
        }
        if (safe) {
          v = vrev;
          w = feasible;
          // Pre-straighten turned wheels before backing up at full reverse speed.
          smooth_4ws_.apply_prealign_taper(v, w, last_steer_err_rad_, packet_->chassis_geometry[6] + .002);
          state_ = "REVERSING";
          reason = "reverse_recovery";
        }
      } else if (safe) {
        safe = false;
        physical_reason_ = "reverse_native_model_rejected";
      }
    }
    if (!safe || travelled >= target_dist || elapsed >= reverse_timeout_) {
      v = w = 0.;
      state_ = "WAITING_FOR_REPLAN";
      recovery_policy_.record_reverse_finished(travelled, kTune.reverse_min_travel_m, now_s);
      reverse_attempts_ = recovery_policy_.total_attempts();
      if (travelled < 0.02) has_last_reverse_hit_ = false;
      if (travelled < kTune.reverse_min_travel_m) reverse_cooldown_until_ = now_s + kTune.reverse_retry_cooldown_s;
      reason = travelled >= target_dist
                   ? "reverse_complete_replan"
                   : (elapsed >= reverse_timeout_ ? "reverse_timeout_replan" : "reverse_not_safe");
      reverse_active_ = false;
      if (travelled >= kTune.reverse_min_travel_m) {
        adopt_next_valid_curve_ = true;
        reverse_replan_pending_ = true;
        reverse_replan_since_s_ = now_s;
        // Do not set the forward-corridor gate here: while WAITING v==0,
        // can_resume would be false forever and the gate would deadlock,
        // falling into an endless REAR_LOOK_SCAN loop. The post-reverse
        // packet gate below already serializes the new trajectory.
        waiting_for_corridor_clearance_ = false;
        reset_clearance_confirmation();
        // Evict stale pre-reverse curves that are now strongly misaligned so we
        // immediately adopt the fresh post-reverse bypass instead of crawling sideways.
        if (curve_ && have_pose_) {
          const double cur_s = curve_->nearest(x_, y_);
          const auto cur_pt = curve_->at(cur_s);
          if (std::hypot(cur_pt.x - x_, cur_pt.y - y_) > 0.25 ||
              std::abs(wrap(cur_pt.yaw - yaw_)) > 0.75) {
            curve_.reset();
            progress_s_ = 0.;
          }
        }
        publish_replan();
      } else {
        request_replan();
      }
    }
  }

  void handle_rear_look_scan(bool can_pivot, double now_s, double& v, double& w, std::string& reason) {
    v = w = 0.;
    constexpr double kRearLookTimeoutS = 14.0;
    constexpr double kRearLookTolRad = 0.14;
    constexpr double kRearLookDwellS = 0.60;
    const double elapsed = now_s - rear_look_start_s_;
    if (!can_pivot || elapsed >= kRearLookTimeoutS) {
      recovery_policy_.record_rear_look_completed(now_s, false);
      rear_look_active_ = false;
      state_ = "WAITING_FOR_REPLAN";
      reason = !can_pivot ? "rear_look_leg_gate_blocked" : "rear_look_timeout_replan";
      request_replan();
      return;
    }
    if (measured_v_ > .04 || std::abs(v_) > .005) {
      reason = "braking_before_rear_look_scan";
      return;
    }
    double err = wrap(rear_look_target_yaw_ - yaw_);
    if (rear_look_dir_ != 0 && std::abs(err) > 2.4 && err * rear_look_dir_ < 0.) {
      err += (rear_look_dir_ > 0 ? 2. * M_PI : -2. * M_PI);
    }
    if (std::abs(err) <= kRearLookTolRad) {
      if (rear_look_dwell_since_ <= 0.) {
        rear_look_dwell_since_ = now_s;
      }
      request_replan();
      if (now_s - rear_look_dwell_since_ >= kRearLookDwellS) {
        recovery_policy_.record_rear_look_completed(now_s, true);
        reverse_attempts_ = recovery_policy_.total_attempts();
        rear_look_active_ = false;
        rear_look_dwell_since_ = 0.;
        state_ = "WAITING_FOR_REPLAN";
        reason = "rear_look_scan_complete_replan";
        publish_replan();
      } else {
        reason = "rear_look_confirming_rear_map";
      }
      return;
    }
    rear_look_dwell_since_ = 0.;
    if (!sweep_delta(err)) {
      recovery_policy_.record_rear_look_completed(now_s, false);
      rear_look_active_ = false;
      state_ = "WAITING_FOR_REPLAN";
      physical_reason_ = "rear_look_swept_volume_occupied";
      reason = physical_reason_;
      request_replan();
      return;
    }
    const double requested = navigation::limit(1.2 * err, wmax_);
    double feasible = 0.;
    if (model_limited(0., requested, feasible) && std::abs(feasible) > .01) {
      w = feasible;
      state_ = "REAR_LOOK_SCAN";
      reason = "rear_look_scanning_rear";
    } else {
      recovery_policy_.record_rear_look_completed(now_s, false);
      rear_look_active_ = false;
      state_ = "WAITING_FOR_REPLAN";
      reason = "rear_look_wheel_model_rejected";
      request_replan();
    }
  }

  void handle_settling(bool can_pivot, bool at_goal, double desired, double align_tol,
                       double state_elapsed, double now_s, double& v, double& w, std::string& reason) {
    v = w = 0.;
    if (!can_pivot) {
      state_ = "MOVING";
      settle_since_ = 0.;
      reason = "leg_home_gate_released_settle";
    } else if (std::abs(wrap(desired - yaw_)) > std::max(.10, align_tol + .02)) {
      state_ = "ALIGN";
      settle_since_ = 0.;
      reason = "heading_changed_during_settle";
    } else if (measured_v_ > .01 || std::abs(measured_w_) > .02) {
      settle_since_ = 0.;
      reason = "braking_after_rotation";
    } else if (!settle_since_) {
      settle_since_ = now_s;
      reason = "settling_after_rotation";
    } else if (now_s - settle_since_ >= .20 ||
               (state_elapsed >= 1.0 && measured_v_ < .03 && std::abs(measured_w_) < .05)) {
      state_ = at_goal ? "VERIFYING_ARRIVAL" : "MOVING";
      settle_since_ = 0.;
      settle_enter_s_ = 0.;
      start_aligned_ = true;
      reason = "";
    } else {
      reason = "settling_after_rotation";
    }
  }

  void handle_in_place_pivot(double target_yaw, std::optional<double> explicit_w,
                             bool allow_reverse_on_blocked, double state_elapsed, double dt, double now_s,
                             double& w, std::string& reason, bool fine_dock_pivot = false) {
    const bool was_rotating = (state_ == "ROTATING");
    state_ = "ALIGN";
    const double brake_v_lim = was_rotating ? .06 : .03;
    if (measured_v_ > brake_v_lim || std::abs(v_) > .005) {
      reason = "braking before alignment";
      return;
    }
    if (sweep(target_yaw)) {
      double eff_wmax = wmax_;
      if (fine_dock_pivot || arrival_zone_) {
        const double error = std::abs(wrap(target_yaw - yaw_));
        // The existing pivot slew limiter ramps between the two caps.
        eff_wmax = std::min(wmax_, error > 0.45 ? 0.22 : kTune.final_dock_wmax_radps);
      }
      double requested = 0.;
      if (explicit_w.has_value()) {
        requested = navigation::limit(*explicit_w, eff_wmax);
      } else {
        double err = wrap(target_yaw - yaw_);
        if (pivot_dir_ != 0 && std::abs(err) > 2.4) {
          if (err * pivot_dir_ < 0.) err += (pivot_dir_ > 0 ? 2. * M_PI : -2. * M_PI);
        } else if (std::abs(err) > 1e-3) {
          pivot_dir_ = (err >= 0. ? 1 : -1);
        }
        requested = navigation::limit(1.2 * err, eff_wmax);
      }
      // Smooth slew-rate ramp for in-place pivot: eliminates 0 -> +-0.22 rad/s
      // single-tick jumps (11 rad/s^2) while clearing the 0.01 rad/s native floor.
      const double max_step = std::max(0.025, kTune.w_slew_rate_radps2 * std::max(0.01, dt));
      const double ramped_w = std::clamp(requested, w_ - max_step, w_ + max_step);
      double feasible = 0.;
      if (model_limited(0., ramped_w, feasible) && std::abs(feasible) > .01) {
        w = feasible;
        state_ = "ROTATING";
        if (!explicit_w.has_value() && std::abs(feasible - ramped_w) > .02) reason = "steering_limited_rotation";
      } else {
        reason = "native wheel model rejected rotation at all feasible rates";
        request_replan();
      }
      return;
    }
    reason = packet_->rotation_observed ? "rotation swept volume occupied; SCAN replan requested"
                                        : "waiting for full-azimuth scan";
    const bool close_pivot_intrusion = !clear(x_, y_, yaw_, .01);
    const bool same_failed_hit = !close_pivot_intrusion && is_same_failed_hit(now_s, .25);
    if (allow_reverse_on_blocked && packet_->rotation_observed && reverse_enabled_ &&
        forward_detour_until_s_ > 0. && now_s >= forward_detour_until_s_ && !same_failed_hit &&
        recovery_policy_.can_reverse(now_s) &&
        (history_reverse_safe(now_s) || scene_snapshot_.has_observed_free())) {
      begin_reverse_recovery(now_s);
      state_ = "REVERSING";
      reason = "reverse_for_rotation_clearance";
    } else if (!arrival_zone_) {
      // Phase 4.6.2: Arm forward_detour_until_s_ ONCE (never std::max(now_s + 1.5)
      // on every 50 Hz tick, which pushed the deadline forward forever!).
      if (forward_detour_until_s_ <= 0.) {
        forward_detour_until_s_ = now_s + (close_pivot_intrusion ? 0.8 : 1.0);
      }
      state_ = "WAITING_FOR_REPLAN";
      reason = "blocked_pivot_forward_detour_required";
      physical_reason_ = reason;
      request_replan();
    } else {
      request_replan();
    }
  }

  double active_admitted_speed() const {
    return admitted_speed_ > 0. ? admitted_speed_ : (packet_ ? packet_->max_speed : 0.);
  }

  void handle_final_approach(double distance, double dt, double now_s,
                             double& v, double& w, std::string& reason) {
    if (!final_approach_active_) {
      final_approach_best_ = distance;
      final_approach_bad_since_ = 0.;
    }
    final_approach_active_ = true;
    final_approach_best_ = std::min(final_approach_best_, distance);
    if (distance > final_approach_best_ + .08) {
      if (!final_approach_bad_since_) final_approach_bad_since_ = now_s;
    } else {
      final_approach_bad_since_ = 0.;
    }
    if (final_approach_bad_since_ && now_s - final_approach_bad_since_ >= .8) {
      v = w = 0.;
      state_ = "WAITING_FOR_REPLAN";
      reason = "final_approach_distance_increased";
      physical_reason_ = reason;
      final_approach_active_ = false;
      request_replan();
      return;
    }
    const double heading = std::atan2(packet_->goal.y - y_, packet_->goal.x - x_);
    const double heading_err = wrap(heading - yaw_);
    const double cos_h = std::cos(heading_err);
    // Phase 4.6.15 Anti-Lateral-Reverse-Bounce Guard:
    // If already within 6.5 cm with final yaw aligned and the remaining offset is purely
    // perpendicular (|cos_h| < 0.32 -> |bearing_err| in [71, 109] deg), straight forward/reverse
    // cannot reduce lateral error and would only back out to 10+ cm and destroy aligned yaw.
    const bool yaw_already_ok =
        !final_yaw_ || std::abs(wrap(packet_->goal_yaw - yaw_)) <= (final_yaw_tolerance_ + 0.05);
    if (distance <= std::max(arrival_exit_radius_, 0.065) && yaw_already_ok && std::abs(cos_h) < 0.32) {
      arrival_zone_ = true;
      v = w = 0.;
      smooth_4ws_.invalidate();
      state_ = "VERIFYING_ARRIVAL";
      reason = "lateral_offset_within_dock_tolerance";
      return;
    }
    const double active_speed = (admitted_speed_ > 0.) ? std::max(admitted_speed_, min_moving_speed_) : packet_->max_speed;
    double cap = std::min({vmax_, active_speed, final_approach_speed_});
    double steer_err = heading_err;
    double v_target = 0.;
    // Phase 4.6.2 Smooth Final-20cm Glide:
    // Outside 0.14 m keep >= min_moving_speed_; inside 0.14 m taper gently down to
    // 0.035..0.06 m/s with responsive curvature so the robot converges directly into
    // arrival_enter_radius_ without lateral overshoot or FINAL_APPROACH <-> ROTATING bounce.
    const double close_floor = std::clamp(0.45 * distance, 0.035, 0.06);
    const double fa_floor = (distance > 0.14) ? std::min(cap, min_moving_speed_) : std::min(cap, close_floor);
    if (cos_h >= 0.) {
      v_target = std::max(fa_floor, cap * cos_h);
    } else {
      v_target = -std::max(std::min(cap, close_floor), std::min(cap, .10) * (-cos_h));
      steer_err = wrap(heading + M_PI - yaw_);
    }
    const double min_fa_v = packet_->chassis_geometry[6] + .002;
    const double up = accel_ * dt;
    const double down = up * kTune.decel_ramp_factor;
    // Brake faster in either direction, keeping acceleration bounded across zero.
    v = std::clamp(v_target, std::max(v_ - down, std::min(v_, 0.) - up),
                             std::min(v_ + down, std::max(v_, 0.) + up));
    if (std::abs(v) < min_fa_v && std::abs(v_target) >= min_fa_v) {
      v = (v_target >= 0. ? min_fa_v : -min_fa_v);
    }
    // Speed-decoupled curvature control + 2 deg deadband + universal 4WS smooth filter
    // inside FINAL_APPROACH so wheels never jitter or jump near the goal.
    constexpr double kFaDeadbandRad = 0.035;
    double eff_steer = 0.0;
    if (std::abs(steer_err) > kFaDeadbandRad) {
      eff_steer = (steer_err > 0.0 ? 1.0 : -1.0) * (std::abs(steer_err) - kFaDeadbandRad);
    }
    const double fa_kappa = std::clamp(1.8 * std::sin(eff_steer) / std::max(0.20, distance),
                                       -smooth_4ws_.cfg.max_curvature, smooth_4ws_.cfg.max_curvature);
    w = v * fa_kappa;
    const std::array<double, 4> meas_q = {q_[0], q_[1], q_[2], q_[3]};
    smooth_4ws_.filter_translating(v, w, dt, meas_q, fa_floor, wmax_);
    double limited_w = 0.;
    bool safe = std::abs(v) >= packet_->chassis_geometry[6] && model_limited(v, w, limited_w);
    if (safe) {
      w = limited_w;
      smooth_4ws_.apply_prealign_taper(v, w, last_steer_err_rad_, fa_floor);
      double px = x_, py = y_, a = yaw_;
      const double horizon = .4 + std::abs(v) / std::min(accel_, packet_->max_accel);
      for (double t = 0; t <= horizon; t += kTune.arc_step_s) {
        if (!clear(px, py, a, 0.)) { safe = false; break; }
        a += w * kTune.arc_step_s;
        px += v * std::cos(a) * kTune.arc_step_s;
        py += v * std::sin(a) * kTune.arc_step_s;
      }
    }
    if (!safe) {
      v = w = 0.;
      smooth_4ws_.invalidate();
      state_ = "WAITING_FOR_REPLAN";
      reason = "final_approach_no_safe_direct_command";
      physical_reason_ = reason;
      final_approach_active_ = false;
      request_replan();
    } else {
      smooth_4ws_.sync_actual(v, w);
      state_ = "FINAL_APPROACH";
      start_aligned_ = true;
      execution_time_ += dt;
    }
  }

  bool evaluate_forward_arc_safety(double& v, double& w, double distance, int& safety_reductions,
                                   std::optional<ForwardClearanceRejection>& first_rejection) {
    const double decel = std::min(accel_, packet_->max_accel);
    const bool use_fast = fast_scene_.valid() && (steady() - fast_scene_rx_ <= 0.35);
    for (int reduction = 0; reduction < kTune.arc_max_reductions; reduction++) {
      double limited_w = 0.;
      if (model_limited(v, w, limited_w)) {
        const double trial_w = limited_w;
        ClearanceFailure failure;
        double check_v = 0.;
        const bool slow_ok = safety_evaluator_.check_motion(
            scene_snapshot_, curve_.get(), progress_s_, x_, y_, yaw_, v, trial_w, decel, &failure, &check_v);
        const bool fast_ok =
            !use_fast ||
            safety_evaluator_.check_motion(
                fast_scene_, nullptr, 0., x_, y_, yaw_, v, trial_w, decel, &failure, &check_v);
        if (slow_ok && fast_ok) {
          w = trial_w;
          return true;
        }
        if (!first_rejection && failure.cause != nullptr) {
          first_rejection = ForwardClearanceRejection{
              failure, rclcpp::Time(packet_->scene_stamp).nanoseconds(), revision_, v, check_v, trial_w};
        }
      }
      v *= kTune.arc_reduction_factor;
      w *= kTune.arc_reduction_factor;
      safety_reductions++;
      if (distance > final_approach_radius_ && v < min_moving_speed_) break;
    }
    return false;
  }

  const std::vector<navigation::DynamicObstacleTrack>* fresh_dynamic_tracks(double now_s) const {
    return !dynamic_tracks_.empty() && now_s - dynamic_tracks_rx_ <= 0.8 ? &dynamic_tracks_ : nullptr;
  }

  void handle_cruise_moving(const navigation::Sample& p, double distance, double route_yaw,
                            double align_tol, bool terminal, bool can_pivot, bool oncoming_threat, double dt, double now_s,
                            double& v, double& w, double& v_before_scale, int& safety_reductions,
                            std::string& reason) {
    arrival_since_ = 0.;
    double remaining = curve_->length - progress_s_;
    // Prevent a single sharp-corner kinematic retime from dragging the whole
    // cruise trajectory down to 0.015 m/s; keep cruise cap >= min_moving_speed_
    // (0.10 m/s) while FourWsSmoothFilter + ForwardSafetyEvaluator enforce real
    // steering-rate and collision safety dynamically.
    const double cruise_floor = std::min(vmax_, min_moving_speed_);
    double cap = std::min(vmax_, std::max(active_admitted_speed(), cruise_floor));
    if (speed_safety_scale_enabled_) cap = std::max(cruise_floor, cap * steering_scale_);
    try {
      auto bridge = health_.at("bridge");
      if (bridge.contains("pose_prediction") && bridge["pose_prediction"].value("source_age_s", 0.) > 1.5)
        cap = std::min(cap, .10);
    } catch (...) {
    }
    double stop = terminal ? std::max(0., distance - .04) : remaining;
    cap = navigation::braking_speed(cap, std::min(accel_, packet_->max_accel), std::max(0., stop - .02));
    // Curvature-adaptive lookahead: longer on straights (ultra-damped, zero weave),
    // slightly tighter on sharp curves so we don't clip inner corners.
    const double curv_shorten = std::clamp(0.18 * std::abs(smooth_4ws_.kappa()), 0.0, 0.22);
    const double look_dist =
        std::clamp(kTune.lookahead_min_m + 0.12 + kTune.lookahead_vel_gain_s * std::max(0., v_) - curv_shorten,
                   kTune.lookahead_min_m, kTune.lookahead_max_m + 0.05);
    auto ahead = curve_->at(std::min(curve_->length, progress_s_ + look_dist));
    if (terminal && distance < .35) {
      ahead.x = packet_->goal.x;
      ahead.y = packet_->goal.y;
      ahead.yaw = p.yaw;
    }
    auto command = navigation::feedback(p, ahead, x_, y_, yaw_, cap, wmax_);

    const double cruise_yaw_err = std::abs(wrap(route_yaw - yaw_));
    const double slow_pivot_thresh = kTune.cruise_pivot_yaw_rad * 0.90;  // ~60 deg
    if (!oncoming_threat && distance > final_approach_radius_ && command.v < min_moving_speed_ &&
        std::abs(command.w) > .08 && cruise_yaw_err > slow_pivot_thresh) {
      v = w = 0.;
      if (can_pivot) {
        handle_in_place_pivot(route_yaw, command.w, /*allow_reverse_on_blocked=*/true, 0., dt, now_s, w, reason);
      } else {
        state_ = "WAITING_FOR_REPLAN";
        reason = "cruise_speed_below_minimum_threshold";
        physical_reason_ = reason;
        request_replan();
      }
      if (remaining < keep_curve_remaining_m()) request_replan();
      return;
    }

    const double min_start_v = packet_->chassis_geometry[6] + .002;
    const double min_cruise_v = (distance > final_approach_radius_)
                                    ? std::min(cap, min_moving_speed_)
                                    : min_start_v;
    const double v_hi = std::max(v_ + accel_ * dt, min_cruise_v);
    const double v_lo = std::max(0., v_ - accel_ * kTune.decel_ramp_factor * dt);
    v = std::clamp(command.v, std::min(command.v, v_lo), v_hi);
    if (v < v_lo && command.v < v_) v = std::max(command.v, v_lo);
    if (distance > final_approach_radius_ && command.v >= min_start_v && v < min_cruise_v) {
      v = min_cruise_v;
    }
    w = (command.v > 0.015) ? v * (command.w / command.v) : 0.0;
    const double tracking_v = v;
    const double tracking_w = w;
    const auto* dyn_ptr = fresh_dynamic_tracks(now_s);
    bool certified_dynamic_escape = false;
    arc_rollout_active_ = false;
    dynamic_yield_active_ = false;
    fast_cloud_active_ = false;
    speed_yield_active_ = false;
    const navigation::SceneSnapshot* fast_ptr =
        (fast_scene_.valid() && (now_s - fast_scene_rx_ <= 0.35)) ? &fast_scene_ : nullptr;
    if (scene_snapshot_.valid() && distance > final_approach_radius_ && (v > 1e-4 || oncoming_threat)) {
      // Planning/execution consistency (4.6.1): if the planned curve_ is already
      // collision-free over the next 1.4 m (on both slow & fast scenes) and no live
      // moving track threatens it, trust Pure-Pursuit + FourWsSmoothFilter to follow
      // the planned curve cleanly without fighting it!
      bool planned_curve_clear = (dyn_ptr == nullptr) && curve_ && (remaining >= 0.60);
      if (planned_curve_clear) {
        // Phase 4.6.17 Bypass Hysteresis: enter dodge at 0.0 m margin, require +0.06 m
        // extra clearance to exit dodge so boundary noise never chatters straight <-> dodge.
        const double clear_hyst_m =
            (lattice_active_since_ > 0.0 || (now_s - last_speed_cap_s_) <= 1.0) ? 0.06 : 0.0;
        const double check_end = std::min(curve_->length, progress_s_ + 2.00);
        for (double cs = progress_s_; cs <= check_end + 1e-6; cs += 0.12) {
          const auto cp = curve_->at(cs);
          if (!scene_snapshot_.clear(cp.x, cp.y, cp.yaw, clear_hyst_m) ||
              (fast_ptr && !fast_ptr->clear(cp.x, cp.y, cp.yaw, clear_hyst_m))) {
            planned_curve_clear = false;
            break;
          }
        }
      }
      if (!planned_curve_clear) {
        planned_clear_since_s_ = 0.0;
        // Align lattice lookahead with the active planned curve_ first (only fall back
        // to global_guide_ near the tail of curve_) so dodge direction matches the planner.
        const double guide_look = dyn_ptr ? 2.30 : 2.00;
        auto rollout_goal = curve_->at(std::min(curve_->length, progress_s_ + guide_look));
        double gx = rollout_goal.x, gy = rollout_goal.y;
        if (remaining < 0.80 && global_guide_.size() >= 2) {
          size_t best_i = 0;
          double best_d2 = 1e18;
          for (size_t i = 0; i < global_guide_.size(); ++i) {
            const double d2 = (global_guide_[i][0] - x_) * (global_guide_[i][0] - x_) +
                              (global_guide_[i][1] - y_) * (global_guide_[i][1] - y_);
            if (d2 < best_d2) { best_d2 = d2; best_i = i; }
          }
          if (best_d2 <= 2.25) {
            double acc = 0.0;
            size_t idx = best_i;
            while (idx + 1 < global_guide_.size() && acc < guide_look) {
              acc += std::hypot(global_guide_[idx + 1][0] - global_guide_[idx][0],
                                global_guide_[idx + 1][1] - global_guide_[idx][1]);
              ++idx;
            }
            gx = global_guide_[idx][0];
            gy = global_guide_[idx][1];
          }
        }
        // Phase 4.6.4 Bottom-Half 16 Hz Lattice Refresh Cache:
        // Refresh full 4WS S-curve search at ~16 Hz during smooth cruise (or immediately
        // on state transition / fresh /cloud update) so 50 Hz tick() stays < 1.5 ms!
        const bool need_lattice_refresh =
            !lattice_cache_valid_ || (now_s - lattice_cache_at_ >= 0.06) ||
            dynamic_tracks_rx_ > lattice_cache_at_ ||
            (state_ != "MOVING") || (fast_ptr && fast_scene_rx_ > lattice_cache_at_);
        if (need_lattice_refresh) {
          // A sharp replan can leave pure pursuit with almost no forward speed.
          // Offer the acceleration-limited cruise speed to the oncoming search.
          const double rollout_v = oncoming_threat ? std::min(vmax_, v_hi) : tracking_v;
          const double rollout_w = oncoming_threat
              ? navigation::limit(tracking_w * rollout_v / std::max(tracking_v, min_cruise_v), wmax_)
              : tracking_w;
          lattice_cached_ro_ = lattice_planner_.select_command(
              scene_snapshot_, x_, y_, yaw_, rollout_v, rollout_w, gx, gy,
              min_cruise_v, wmax_, std::min(accel_, packet_->max_accel), dyn_ptr, fast_ptr);
          lattice_cache_at_ = now_s;
          lattice_cache_valid_ = true;
        }
        const auto& ro = lattice_cached_ro_;
        certified_dynamic_escape = ro.certified_dynamic_escape && dyn_ptr;
        if (ro.active) {
          v = ro.v;
          w = ro.w;
          arc_rollout_active_ = true;
          dynamic_yield_active_ = ro.dynamic_triggered;
          fast_cloud_active_ = ro.fast_triggered;
          speed_yield_active_ = ro.speed_yielded;
          if (lattice_active_since_ <= 0.0) {
            lattice_active_since_ = now_s;
          } else if (!oncoming_threat && now_s - lattice_active_since_ >= 1.50) {
            // Sync planner only on prolonged bypass (>= 1.5 s) so short pedestrian
            // dodges finish smoothly without SCAN flipping left/right mid-maneuver.
            request_replan();
            lattice_active_since_ = now_s;
          }
        } else {
          lattice_active_since_ = 0.0;
        }
      } else {
        lattice_active_since_ = 0.0;
        if (!oncoming_threat) {
          if (planned_clear_since_s_ <= 0.0) {
            planned_clear_since_s_ = now_s;
          } else if (now_s - planned_clear_since_s_ >= 0.45) {
            lattice_planner_.reset();
          }
        } else {
          planned_clear_since_s_ = 0.0;
        }
      }
    }
    cbf_active_ = false;
    if (cbf_enabled_ && scene_snapshot_.valid() && v > 1e-4) {
      const auto cbf_res = cbf_filter_.filter(
          scene_snapshot_, x_, y_, yaw_, v, w, wmax_, dyn_ptr, fast_ptr, certified_dynamic_escape);
      if (cbf_res.active) {
        // Keep at least min_cruise_v so ForwardSafetyEvaluator always makes the
        // hard collision verdict (producing first_rejection / has_blocked_hit if
        // truly blocked, or gliding through if safe) without silent v=0 livelock.
        v = std::max(cbf_res.v, std::min(v, min_cruise_v));
        w = cbf_res.w;
        cbf_active_ = true;
      }
    }
    if (arc_rollout_active_ || cbf_active_ || dynamic_yield_active_) {
      last_speed_cap_s_ = now_s;
    } else if (v > v_ && v_ > 0.02 && (now_s - last_speed_cap_s_) <= 0.20) {
      // Briefly soften acceleration after obstacle avoidance.
      v = std::min(v, v_ + std::min(accel_, 0.22) * std::max(0.01, dt));
    }
    // Phase 4.6.1 + 4.6.2: Run Universal 4WS curvature LPF + curvature-rate clamp AFTER
    // Pure-Pursuit, Lattice, and CBF so discrete avoidance steps NEVER cause abrupt
    // 4WS wheel swings while rolling — EXCEPT when breaking out from a standstill
    // (v_ == 0) along an active Lattice/CBF escape arc: seed smooth_4ws_ directly to
    // the collision-free escape curvature (apply_prealign_taper below aligns the 4WS
    // wheels at crawl speed) so standstill LPF never squashes an escape curve into
    // a straight-ahead collision!
    const double v_pre_smooth = v;
    const double w_pre_smooth = w;
    const std::array<double, 4> meas_q = {q_[0], q_[1], q_[2], q_[3]};
    const bool from_standstill_escape =
        (std::abs(v_) < 0.02 && measured_v_ < 0.03) &&
        (arc_rollout_active_ || cbf_active_) && v > 1e-3;
    if (from_standstill_escape) {
      // Phase 4.6.17 Smooth escape start: cap initial curvature jump to <= 0.90 m^-1
      // (~14 deg wheel angle < 17 deg chassis mode_switch_psi_rad) to prevent wheel jerk;
      // if a tight obstacle truly requires full curvature, the safety fallback below adopts it.
      const double meas_k =
          navigation::FourWsSmoothFilter::measured_wheel_kappa(meas_q, smooth_4ws_.cfg.wheel_base_x_m);
      const double target_k = std::clamp(w / v, -smooth_4ws_.cfg.max_curvature, smooth_4ws_.cfg.max_curvature);
      smooth_4ws_.reset(std::clamp(target_k, meas_k - 0.90, meas_k + 0.90));
    }
    const double escape_curvature_rate_scale = oncoming_threat && certified_dynamic_escape
        ? std::clamp(packet_->max_steering_rate /
                         (smooth_4ws_.cfg.wheel_base_x_m * smooth_4ws_.cfg.max_dkappa_dt),
                     1.0, 2.0)
        : (!oncoming_threat && (arc_rollout_active_ || cbf_active_) ? 1.35 : 1.0);
    smooth_4ws_.filter_translating(v, w, dt, meas_q, min_cruise_v, wmax_, escape_curvature_rate_scale);
    if (!from_standstill_escape) {
      const double eff_w_slew = (oncoming_threat && certified_dynamic_escape)
                                    ? std::max(kTune.w_slew_rate_radps2, 1.25)
                                    : kTune.w_slew_rate_radps2;
      w = std::clamp(w, w_ - eff_w_slew * dt, w_ + eff_w_slew * dt);
    }

    std::optional<ForwardClearanceRejection> first_rejection;
    bool safe = evaluate_forward_arc_safety(v, w, distance, safety_reductions, first_rejection);
    // Phase 4.6.14 + 4.6.21: If FourWsSmoothFilter / w_slew_rate flattened a valid Lattice/CBF
    // escape arc into a safety rejection, try a wheel-friendly half-step curvature (<= 0.85 m^-1
    // from measured wheels -> < 14 deg, avoiding 17 deg chassis mode-switch whip) first, then
    // fall back to full un-squashed escape curvature if needed.
    if (!safe && (arc_rollout_active_ || cbf_active_) && v_pre_smooth >= packet_->chassis_geometry[6]) {
      const double meas_k =
          navigation::FourWsSmoothFilter::measured_wheel_kappa(meas_q, smooth_4ws_.cfg.wheel_base_x_m);
      const double raw_k = std::clamp(w_pre_smooth / v_pre_smooth,
                                      -smooth_4ws_.cfg.max_curvature, smooth_4ws_.cfg.max_curvature);
      const double gentle_k = std::clamp(raw_k, meas_k - 0.85, meas_k + 0.85);
      for (const double try_w : {v_pre_smooth * gentle_k, w_pre_smooth}) {
        double v_esc = v_pre_smooth;
        double w_esc = try_w;
        int esc_reductions = safety_reductions;
        std::optional<ForwardClearanceRejection> esc_rejection;
        if (evaluate_forward_arc_safety(v_esc, w_esc, distance, esc_reductions, esc_rejection) &&
            v_esc >= packet_->chassis_geometry[6]) {
          v = v_esc;
          w = w_esc;
          safety_reductions = esc_reductions;
          first_rejection.reset();
          smooth_4ws_.sync_actual(v, w);
          safe = true;
          break;
        }
      }
    }
    if (!safe || v < packet_->chassis_geometry[6]) {
      // Phase 4.6.21 Soft-Margin Gentle Decel vs Real-Collision Hard Stop:
      // If the physical hull still has >= 4 cm real clearance (not imminent collision)
      // and robot is rolling > 0.06 m/s, ramp speed down smoothly at 0.60 m/s^2 while
      // preserving curvature instead of slamming v=w=0 in one 20 ms tick and locking corridor_gate_.
      double cur_c0 = scene_snapshot_.valid() ? scene_snapshot_.min_signed_clearance(x_, y_, yaw_) : 0.0;
      if (fast_ptr && fast_ptr->valid()) {
        cur_c0 = std::min(cur_c0, fast_ptr->min_signed_clearance(x_, y_, yaw_));
      }
      if (!safe && cur_c0 >= 0.04 && v_ > 0.06) {
        const double decel_v = std::max(0.0, v_ - 0.60 * std::max(0.01, dt));
        if (decel_v >= packet_->chassis_geometry[6]) {
          const double cur_k = (v_ > 0.02) ? std::clamp(w_ / v_, -smooth_4ws_.cfg.max_curvature,
                                                        smooth_4ws_.cfg.max_curvature)
                                           : 0.0;
          v = decel_v;
          w = v * cur_k;
          smooth_4ws_.sync_actual(v, w);
          last_speed_cap_s_ = now_s;
          state_ = "MOVING";
          reason = "soft_margin_gentle_decel";
          return;
        }
      }
      if (first_rejection) {
        physical_reason_ = "corrected_command_collision_unknown_or_outside_scene";
        forward_clearance_rejection_ = first_rejection;
        const bool confirmed_block = corridor_gate_.on_blocked_tick(
            rclcpp::Time(packet_->scene_stamp).nanoseconds(),
            rclcpp::Time(packet_->rotation_stamp).nanoseconds());
        if (confirmed_block) {
          if (!waiting_for_corridor_clearance_) {
            publish_replan();
          }
          waiting_for_corridor_clearance_ = true;
          const bool close_now = !clear(x_, y_, yaw_, .01);
          const double detour_wait = close_now ? 0.8 : 1.0;
          if (forward_detour_until_s_ <= 0.) {
            forward_detour_until_s_ = now_s + detour_wait;
          } else if (close_now) {
            forward_detour_until_s_ = std::min(forward_detour_until_s_, now_s + detour_wait);
          }
          // Phase 4.6.2: Do NOT overwrite last_reverse_hit_x_/y_ here! It must only
          // record the hit inside begin_reverse_recovery(), otherwise same_failed_hit
          // becomes identically true (0.0 < 0.35) on every subsequent obstacle!
          compare_braking_sweep(*first_rejection, now_s);
        }
      }
      v = w = 0.;
      smooth_4ws_.invalidate();
      state_ = "WAITING_FOR_REPLAN";
      reason = physical_reason_.empty() ? "no_safe_command_above_native_translation_threshold" : physical_reason_;
      request_replan();
    } else {
      if (!waiting_for_corridor_clearance_) {
        corridor_gate_.on_clear_tick_when_unblocked();
        forward_clearance_rejection_.reset();
        braking_comparison_.reset();
        forward_detour_until_s_ = 0.;
      }
      v_before_scale = v;
      // Universal anti-scrub steering pre-alignment gate: tapers |v| while
      // preserving exact curvature (w/v) whenever any wheel lags target > 14..22 deg.
      const bool steering_prealigning =
          smooth_4ws_.apply_prealign_taper(v, w, last_steer_err_rad_, min_cruise_v);
      w = navigation::limit(w, wmax_);
      smooth_4ws_.sync_actual(v, w);
      if (steering_prealigning) low_speed_since_ = 0.;
      state_ = "MOVING";
      start_aligned_ = true;
      execution_time_ += dt;
    }

    const double native_min = packet_->chassis_geometry[6];
    const double min_forward = std::max(min_moving_speed_, native_min + .002);
    if (state_ == "MOVING" && distance > final_approach_radius_ && v < min_forward &&
        last_steer_err_rad_ <= smooth_4ws_.cfg.prealign_taper_rad &&
        !waiting_for_corridor_clearance_) {
      if (!low_speed_since_) {
        low_speed_since_ = now_s;
        low_speed_anchor_xy_ = {x_, y_};
        low_speed_anchor_yaw_ = yaw_;
      }
      const double elapsed = now_s - low_speed_since_;
      if (elapsed >= low_speed_scrub_guard_s_) {
        const double min_measured = std::max(native_min, v * .5);
        const double forward = (x_ - low_speed_anchor_xy_[0]) * std::cos(low_speed_anchor_yaw_) +
                               (y_ - low_speed_anchor_xy_[1]) * std::sin(low_speed_anchor_yaw_);
        const bool progressing =
            (measured_forward_v_ >= min_measured && forward >= min_measured * elapsed * .4) ||
            (std::abs(measured_w_) >= .06 && measured_v_ >= native_min);
        if (!progressing) {
          v = w = 0.;
          state_ = "WAITING_FOR_REPLAN";
          reason = "cruise_speed_below_minimum_threshold";
          physical_reason_ = reason;
          request_replan();
        }
        low_speed_since_ = 0.;
      }
    } else {
      low_speed_since_ = 0.;
    }
    if (remaining < keep_curve_remaining_m()) request_replan();
  }

  void publish_status_and_path(double began, double cost, double v, double w, double v_before_scale,
                               int safety_reductions, const std::string& speed_limit_sources,
                               bool ready, const std::string& reason) {
    Progress progress;
    progress.header.stamp = now();
    progress.header.frame_id = "map";
    progress.goal_id = goal_;
    progress.revision = revision_;
    progress.task_id = task_;
    progress.phase = state_;
    progress.arc_length = progress_s_;
    progress.execution_time = execution_time_;
    progress.parameter_time = curve_ ? curve_->at(progress_s_).u : 0.;
    progress.frozen = state_ != "MOVING";
    progress.reverse_attempts = static_cast<uint32_t>(std::max(0, reverse_attempts_));
    if (forward_clearance_rejection_) {
      progress.has_blocked_hit = true;
      progress.blocked_hit_x = forward_clearance_rejection_->clearance.hit[0];
      progress.blocked_hit_y = forward_clearance_rejection_->clearance.hit[1];
    }
    progress_->publish(progress);

    nav_msgs::msg::Path path;
    path.header = progress.header;
    if (curve_ && fresh()) {
      const double span = std::max(0., curve_->length - progress_s_);
      const double step = std::max(.02, span / 1200.);
      for (double s = progress_s_; s <= curve_->length + 1e-6; s += step) {
        auto pt = curve_->at(s);
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path.header;
        pose.pose.position.x = pt.x;
        pose.pose.position.y = pt.y;
        pose.pose.position.z = pt.z;
        pose.pose.orientation.z = std::sin(pt.yaw / 2);
        pose.pose.orientation.w = std::cos(pt.yaw / 2);
        path.poses.push_back(pose);
      }
    }
    display_->publish(path);

    const std::string safety_state =
        estop_ ? "ESTOP"
               : (manual_ ? "MANUAL_OVERRIDE"
                          : ((state_ == "SAFETY_HOLD" || state_ == "WAITING_FOR_FEEDBACK" ||
                              state_ == "WAITING_FOR_REPLAN" || state_ == "WAITING_FOR_STEERING")
                                 ? "SAFETY_HOLD"
                                 : ((state_ == "SETTLING" || state_ == "VERIFYING_ARRIVAL" ||
                                     state_ == "ALIGN" || state_ == "ROTATING")
                                        ? "BRAKE"
                                        : "NORMAL")));
    const std::string motion_state =
        state_ == "REVERSING"
            ? "REVERSE"
            : ((state_ == "ALIGN" || state_ == "ROTATING")
                   ? "PIVOT"
                   : (state_ == "FINAL_APPROACH"
                          ? "FINAL_APPROACH"
                          : (state_ == "MOVING" ? (std::abs(w) > .03 ? "CURVE" : "STRAIGHT") : "STOP")));
    const std::string planning_state =
        (state_ == "WAITING_FOR_REPLAN" || state_ == "FAILED")
            ? "BLOCKED"
            : ((state_ == "WAITING_FOR_FEEDBACK" || state_ == "WAITING_FOR_STEERING")
                   ? "PLAN_HOLD"
                   : (state_ == "FINAL_APPROACH" || state_ == "SETTLING"
                          ? "TERMINAL_HOLD"
                          : (state_ == "MOVING" ? "LOCAL" : "IDLE")));

    std::string waiting_reason;
    if (state_ == "WAITING_FOR_REPLAN") {
      waiting_reason = "planning_response";
      if (waiting_for_corridor_clearance_ ||
          physical_reason_ == "corrected_command_collision_unknown_or_outside_scene")
        waiting_reason = "path_blocked";
      if (reason == "confirming_corridor_clearance")
        waiting_reason = "confirming_clearance";
    }
    if (state_ == "WAITING_FOR_FEEDBACK" && !latest_packet_valid_)
      waiting_reason = "trajectory_unavailable";
    if (waiting_reason.empty() && waiting_for_corridor_clearance_ &&
        (state_ == "SAFETY_HOLD" || state_ == "WAITING_FOR_FEEDBACK") &&
        reason != "static_pcd_drift_detected" && reason != "waiting_for_recovered_scene")
      waiting_reason = "path_blocked";
    Json status = {
        {"task_id", task_}, {"goal_id", goal_}, {"state", state_}, {"phase", state_},
        {"task_state", state_ == "ARRIVED" ? "ARRIVED"
                                           : (state_ == "MOVING" || state_ == "ROTATING"
                                                  ? "RUNNING"
                                                  : (state_ == "MANUAL_OVERRIDE"
                                                         ? "MANUAL"
                                                         : (state_ == "DISABLED" ? "STARTING" : "WAITING")))},
        {"start_ready", ready}, {"reason", reason}, {"enabled", enabled_}, {"paused", paused_},
        {"manual_override", manual_}, {"speed_mps", v}, {"cmd_linear_x", v}, {"cmd_linear_y", 0.},
        {"cmd_angular_z", w}, {"travelled_m", travel_}, {"distance_source", "stamped_odom_twist_integral"},
        {"control_last_ms", cost}, {"control_max_ms", max_cost_}, {"trajectory_id", revision_},
        {"execution_time_s", execution_time_}, {"progress_s", progress_s_}, {"cbf_enabled", cbf_enabled_},
        {"motion_mode", (state_ == "ALIGN" || state_ == "ROTATING") ? "pivot"
                                                                    : (state_ == "FINAL_APPROACH" ? "final_approach" : "translate")},
        {"speed_limit_sources", speed_limit_sources}, {"safety_state", safety_state},
        {"safety_hold_reason", safety_hold_reason_}, {"motion_state", motion_state},
        {"planning_state", planning_state}, {"state_elapsed_s", state_since_ > 0. ? steady() - state_since_ : 0.},
        {"dry_run", dry_}, {"max_speed_mps", vmax_}, {"path_source_used", "scan"},
        {"physical_reason", physical_reason_}, {"legs_home", legs_home()}, {"leg_home_gate", leg_gate_enabled_},
        {"latest_packet_valid", latest_packet_valid_}, {"speed_safety_scale_enabled", speed_safety_scale_enabled_},
        {"low_speed_scrub_guard_s", low_speed_scrub_guard_s_}, {"final_approach_radius_m", final_approach_radius_},
        {"final_approach_stop_m", final_approach_stop_}, {"settle_elapsed_s", settle_enter_s_ > 0. ? steady() - settle_enter_s_ : 0.},
        {"final_approach_speed_mps", final_approach_speed_}, {"reverse_attempts", reverse_attempts_}, {"reverse_target_dist_m", reverse_target_dist_}, {"reverse_replan_pending", reverse_replan_pending_}, {"forward_detour_pending", forward_detour_until_s_ > steady()}, {"same_failed_hit", has_last_reverse_hit_ && (steady() - last_reverse_hit_s_ <= 8.0)}, {"rear_look_attempts", rear_look_attempts_},
        {"reverse_active", reverse_active_}, {"last_blocked_reason", last_blocked_reason_},
        {"steering_scale", steering_scale_}, {"v_before_scale", v_before_scale},
        {"safety_reductions", safety_reductions}, {"pose_x", x_}, {"pose_y", y_}, {"pose_yaw", yaw_},
        {"yaw_error_rad", curve_ ? wrap(curve_->at(progress_s_).yaw - yaw_) : 0.},
        {"goal_yaw_error_rad", (final_yaw_ && packet_) ? wrap(packet_->goal_yaw - yaw_) : 0.},
        {"trajectory_rejection", packet_rejection_},
        {"waiting_for_corridor_clearance", waiting_for_corridor_clearance_},
        {"waiting_reason", waiting_reason},
        {"trajectory_response_age_s",
            last_trajectory_response_rx_ > 0. ? began - last_trajectory_response_rx_ : -1.},
        {"valid_trajectory_response_age_s",
            last_valid_trajectory_rx_ > 0. ? began - last_valid_trajectory_rx_ : -1.},
        {"environment_margin_m", packet_ ? packet_->environment_margin : 0.},
        {"forward_check_extra_margin_m", safety_evaluator_.cfg.clearance_extra_m},
        {"admitted_speed_mps", admitted_speed_},
        {"packet_speed_mps", packet_ ? packet_->max_speed : 0.},
        {"navigation_degraded", admitted_speed_ > 0. && admitted_speed_ < vmax_},
    };
    if (forward_clearance_rejection_) {
      const auto& f = *forward_clearance_rejection_;
      status["forward_clearance_rejection"] = {
          {"cause", f.clearance.cause}, {"checked_pose_xy", f.clearance.checked_pose},
          {"hit_xy", f.clearance.hit}, {"scene_stamp_ns", f.scene_stamp},
          {"revision", f.revision}, {"command_speed_mps", f.command_speed},
          {"check_speed_mps", f.check_speed}, {"yaw_rate_radps", f.yaw_rate},
      };
    }
    if (braking_comparison_) {
      const auto& cmp = *braking_comparison_;
      Json diag = {
          {"scene_stamp_ns", cmp.scene_stamp}, {"completed", cmp.completed},
          {"initial_speed_mps", cmp.initial_speed}, {"yaw_rate_radps", cmp.yaw_rate},
          {"assumed_reaction_s", cmp.reaction_s}, {"assumed_deceleration_mps2", cmp.deceleration},
      };
      if (cmp.failure) {
        diag["failure"] = {{"cause", cmp.failure->cause},
                           {"checked_pose_xy", cmp.failure->checked_pose},
                           {"hit_xy", cmp.failure->hit}};
      }
      status["braking_sweep_comparison"] = std::move(diag);
    }
    if (packet_) status["goal_distance_m"] = std::hypot(packet_->goal.x - x_, packet_->goal.y - y_);
    std_msgs::msg::String out;
    out.data = status.dump();
    status_->publish(out);
    if (finished_ && !(arrived_ && follow_updates_) && state_since_ > 0. && began - state_since_ >= 1.0) {
      RCLCPP_INFO(get_logger(), "Terminal state %s published; exiting controller cleanly", state_.c_str());
      exit_requested_.store(true);
    }
  }

  void tick() {
    std::lock_guard<std::mutex> lk(state_mtx_);
    const double began = steady(), dt = last_tick_ ? std::clamp(began - last_tick_, 0., .1) : .02;
    last_tick_ = began;
    const double execution_time_before_tick = execution_time_;
    if (forward_clearance_rejection_ && have_pose_ &&
        std::hypot(forward_clearance_rejection_->clearance.hit[0] - x_,
                   forward_clearance_rejection_->clearance.hit[1] - y_) > 1.20) {
      forward_clearance_rejection_.reset();
    }
    double v_before_scale = 0.;
    int safety_reductions = 0;
    std::string speed_limit_sources;
    const bool health_fresh = health_rx_ > 0. && began - health_rx_ <= 3.;
    if (health_fresh && health_.contains("static_pcd_drift_detected") &&
        health_["static_pcd_drift_detected"].is_boolean()) {
      const bool blocked = health_["static_pcd_drift_detected"] == true &&
                           health_.contains("static_pcd_drift_policy") &&
                           health_["static_pcd_drift_policy"] == "block";
      if (static_drift_hold_ && !blocked)
        static_drift_recovered_ns_ = now().nanoseconds();
      static_drift_hold_ = blocked;
    }
    const bool waiting_for_recovered_scene = static_drift_recovered_ns_ > 0 &&
        (!packet_ || rclcpp::Time(packet_->scene_stamp).nanoseconds() <= static_drift_recovered_ns_);
    const bool drift_wait = static_drift_hold_ || waiting_for_recovered_scene;
    bool ready = fresh() && !drift_wait && !manual_ && !estop_ && dec_ == 0 && !finished_;
    if (ready && goal_ && goal_ != timed_goal_) {
      timed_goal_ = goal_;
      goal_latency_.record(get_logger(), "goal_to_first_executable",
                           (now().nanoseconds() - static_cast<int64_t>(goal_)) / 1e6);
    }
    double v = 0, w = 0;
    std::string reason = finished_ ? terminal_reason_ : (ready ? "" : feedback_reason_);

    if (!enabled_ && !finished_) {
      state_ = "DISABLED";
      progress_anchor_s_ = 0.;
      blocked_since_s_ = 0.;
    }
    if (paused_ && !finished_ && enabled_) {
      state_ = "PAUSED";
      reason = "user_paused";
      v = w = 0.;
      progress_anchor_s_ = 0.;
      blocked_since_s_ = 0.;
    } else if (manual_) {
      state_ = "MANUAL_OVERRIDE";
      reason = "external command traffic; explicit resume required";
    } else if (estop_ || dec_ != 0) {
      state_ = "ESTOP";
      reason = "chassis stop or emergency stop";
    } else if (drift_wait && !finished_ && enabled_) {
      state_ = "WAITING_FOR_FEEDBACK";
      reason = static_drift_hold_ ? "static_pcd_drift_detected" : "waiting_for_recovered_scene";
      arrival_since_ = 0.;
      arrival_zone_ = false;
      arrival_settle_policy_.reset();
      adopt_next_valid_curve_ = true;
      request_replan();
    } else if (!finished_ && enabled_) {
      const bool pose_fresh_now = have_pose_ && packet_ && (began - pose_rx_ <= live_limit("feedback.pose_max_age_s"));
      bool goal_arrived_now = false;
      if (pose_fresh_now) {
        const double d_goal = std::hypot(packet_->goal.x - x_, packet_->goal.y - y_);
        if (d_goal <= arrival_enter_radius_) arrival_zone_ = true;
        if (d_goal >= effective_arrival_exit_radius()) arrival_zone_ = false;
        const double yaw_gate = (state_ == "VERIFYING_ARRIVAL")
                                    ? (final_yaw_tolerance_ + kTune.arrival_yaw_hysteresis_rad)
                                    : final_yaw_tolerance_;
        goal_arrived_now = arrival_zone_ && (!final_yaw_ || std::abs(wrap(packet_->goal_yaw - yaw_)) <= yaw_gate);
      }
      if (goal_arrived_now) {
        v = w = 0.;
        reason = "";
        pivot_dir_ = 0;
        final_approach_active_ = false;
        update_verifying_arrival(began, .02, .03, reason);
      } else {
        if (have_pose_ && (progress_anchor_s_ <= 0. ||
                           std::hypot(x_ - progress_anchor_x_, y_ - progress_anchor_y_) >= kTune.stagnation_xy_reset_m)) {
          progress_anchor_x_ = x_;
          progress_anchor_y_ = y_;
          progress_anchor_yaw_ = yaw_;
          progress_anchor_s_ = began;
        }
        const double stagnation_s = progress_anchor_s_ > 0. ? began - progress_anchor_s_ : 0.;
        const double state_elapsed = state_since_ > 0. ? began - state_since_ : 0.;
        if (reverse_replan_pending_ && reverse_replan_since_s_ > 0. &&
            began - reverse_replan_since_s_ >= 1.5) {
          reverse_replan_pending_ = false;
          state_ = "WAITING_FOR_REPLAN";
          reason = "reverse_replan_timeout";
          request_replan();
        }
        if (state_ == "WAITING_FOR_FEEDBACK" && state_elapsed >= watchdog_feedback_s_) {
          state_ = "SAFETY_HOLD"; safety_hold_reason_ = "feedback_timeout"; safety_release_since_ = 0.;
        } else if (state_ == "WAITING_FOR_REPLAN" &&
                   began - std::max(state_since_, last_trajectory_response_rx_) >= watchdog_replan_s_) {
          // A fresh rejection is a response too; it reports an unavailable path.
          state_ = "SAFETY_HOLD"; safety_hold_reason_ = "replan_timeout"; safety_release_since_ = 0.;
        } else if (state_ == "WAITING_FOR_STEERING" && state_elapsed >= watchdog_steering_s_) {
          state_ = "SAFETY_HOLD"; safety_hold_reason_ = "steering_timeout"; safety_release_since_ = 0.;
        } else if ((state_ == "ALIGN" && state_elapsed >= watchdog_align_s_) ||
                   (state_ == "ROTATING" && state_elapsed >= std::max(15.0, watchdog_align_s_ * 3.0))) {
          state_ = "SAFETY_HOLD"; safety_hold_reason_ = "alignment_timeout"; safety_release_since_ = 0.;
        }

        const auto* tracks = fresh_dynamic_tracks(began);
        const double goal_dist_now = (have_pose_ && packet_)
            ? std::hypot(packet_->goal.x - x_, packet_->goal.y - y_) : 1e9;
        const bool oncoming_now = tracks && have_pose_ && !arrival_zone_ && packet_ &&
            goal_dist_now > final_approach_radius_ &&
            navigation::nearest_oncoming_dynamic_threat(x_, y_, yaw_, *tracks, std::max(v_, 0.25));
        bool close_moving_track = false;
        if (tracks && have_pose_ && start_aligned_ && state_ == "MOVING" &&
            !arrival_zone_ && goal_dist_now > final_approach_radius_) {
          for (const auto& tr : *tracks) {
            if (std::hypot(tr.vx, tr.vy) >= 0.35 && std::hypot(tr.x - x_, tr.y - y_) <= 3.0) {
              close_moving_track = true;
              break;
            }
          }
        }
        if (oncoming_now) {
          last_oncoming_threat_s_ = began;
          pivot_dir_ = 0;
        }
        const bool oncoming_threat = oncoming_now;
        const bool suppress_pivot_oncoming =
            oncoming_now || close_moving_track ||
            (last_oncoming_threat_s_ > 0. && began - last_oncoming_threat_s_ <= 0.55);

        const bool scene_fresh_for_reverse = sensors_and_scene_fresh() && !manual_ && !estop_ && dec_ == 0 && !finished_;
        // When halted at a blocked corridor and scan_planner has produced zero new
        // trajectory revisions (trajectory_monitor is only re-publishing the frozen
        // pre-block revision), escalate cleanly to SAFETY_HOLD instead of reversing
        // and driving back into the same barrier along the stale curve.
        if (state_ == "WAITING_FOR_REPLAN" && scene_fresh_for_reverse &&
            waiting_for_corridor_clearance_ &&
            last_new_revision_rx_ > 0. && (began - last_new_revision_rx_ >= 2.5) &&
            state_elapsed >= 1.5) {
          state_ = "SAFETY_HOLD";
          safety_hold_reason_ = "no_escape_route_operator";
          safety_hold_revision_ = revision_;
          safety_release_since_ = 0.;
        }
        // Unified liveness anti-lock: previously anti_lock_recovery_reset only ran inside
        // SAFETY_HOLD, which was unreachable while WAITING_FOR_REPLAN kept receiving fresh
        // 4 Hz trajectory responses. Promote soft-lock clearing here (every 6.5 s of zero
        // progress) without relaxing ANY physical safety check (clear/sweep/CBF/reverse).
        if (state_ == "WAITING_FOR_REPLAN" && scene_fresh_for_reverse &&
            stagnation_s >= 6.5 && (began - last_liveness_reset_s_) >= 6.5) {
          last_liveness_reset_s_ = began;
          has_last_reverse_hit_ = false;
          forward_detour_until_s_ = 0.;
          recovery_policy_.reset();
          request_replan();
        }
        if (state_ == "SAFETY_HOLD" && safety_hold_reason_ == "replan_timeout" &&
            began - last_trajectory_response_rx_ >= watchdog_replan_s_) {
          v = w = 0.;
          reason = "replan_timeout";
          request_replan();
        } else if (state_ == "SAFETY_HOLD") {
          handle_safety_hold(ready, stagnation_s, began, v, w, reason);
        } else if (state_ == "REVERSING" && scene_fresh_for_reverse) {
          // Keep reverse recovery running cleanly even while trajectory_monitor marks states[0] invalid
          // due to a close-range human standing inside the front footprint envelope.
          handle_reversing(legs_home(), began, v, w, reason);
        } else if (state_ == "REAR_LOOK_SCAN" && scene_fresh_for_reverse) {
          handle_rear_look_scan(legs_home(), began, v, w, reason);
        } else if ((state_ == "ROTATING" || state_ == "ALIGN") && !ready && !suppress_pivot_oncoming &&
                   scene_fresh_for_reverse && legs_home() && have_pose_ && packet_ &&
                   (curve_ || (arrival_zone_ && final_yaw_))) {
          // Keep in-place pivot uninterrupted when a transient candidate trajectory
          // packet is marked invalid while turning (e.g. a_star_init_zero_paths):
          // rotational safety is independently certified by sweep(desired) on the
          // fresh live scene_snapshot_ + full-azimuth rotation scan.
          double desired = yaw_;
          double align_tol = kTune.mid_route_align_tol_rad;
          if (arrival_zone_ && final_yaw_) {
            desired = packet_->goal_yaw;
            align_tol = final_yaw_tolerance_;
          } else if (curve_) {
            const double cur_s = std::max(progress_s_, curve_->nearest(x_, y_));
            double route_yaw = curve_->at(cur_s).yaw;
            if (curve_->length - cur_s > .30) {
              const auto look = curve_->at(std::min(curve_->length, cur_s + kTune.pivot_chord_lookahead_m));
              if (std::hypot(look.x - x_, look.y - y_) >= kTune.pivot_chord_min_dist_m)
                route_yaw = std::atan2(look.y - y_, look.x - x_);
            }
            const double distance = std::hypot(packet_->goal.x - x_, packet_->goal.y - y_);
            const bool near_goal = !arrival_zone_ && distance <= final_approach_radius_;
            const double approach_heading = std::atan2(packet_->goal.y - y_, packet_->goal.x - x_);
            desired = near_goal ? approach_heading : route_yaw;
          }
          if (std::abs(wrap(desired - yaw_)) <= align_tol) {
            state_ = "SETTLING";
            settle_since_ = 0.;
            settle_enter_s_ = began;
            v = w = 0.;
            reason = "settling_after_rotation";
          } else {
            handle_in_place_pivot(desired, std::nullopt, /*allow_reverse_on_blocked=*/true,
                                  state_elapsed, dt, began, w, reason);
            request_replan();
          }
        } else if (!ready) {
          const bool close_front_intrusion =
              scene_fresh_for_reverse && !latest_packet_valid_ && !clear(x_, y_, yaw_, .01);
          const bool blocked_with_fresh_scene =
              scene_fresh_for_reverse && !latest_packet_valid_ &&
              (close_front_intrusion || waiting_for_corridor_clearance_);
          if (blocked_with_fresh_scene) {
            const bool can_pivot_now = legs_home();
            const auto rec = recovery_policy_.evaluate(
                !reverse_active_ && !rear_look_active_,
                reverse_enabled_,
                history_reverse_safe(began) || scene_snapshot_.has_observed_free(),
                began,
                waiting_for_corridor_clearance_,
                close_front_intrusion,
                can_pivot_now);
            if (rec == navigation::RecoveryDecision::kStartReverse) {
              begin_reverse_recovery(began);
              handle_reversing(can_pivot_now, began, v, w, reason);
            } else if (rec == navigation::RecoveryDecision::kRearLookScan) {
              double target_yaw = 0.;
              int dir = 1;
              if (select_safe_rear_look_yaw(target_yaw, dir)) {
                begin_rear_look_scan(target_yaw, dir, began);
                handle_rear_look_scan(can_pivot_now, began, v, w, reason);
              } else {
                recovery_policy_.record_rear_look_completed(began, false);
                state_ = "WAITING_FOR_FEEDBACK";
                reason = feedback_reason_;
                request_replan();
              }
            } else {
              state_ = "WAITING_FOR_FEEDBACK";
              reason = feedback_reason_;
              request_replan();
            }
          } else {
            state_ = "WAITING_FOR_FEEDBACK";
            reason = feedback_reason_;
            request_replan();
          }
        } else {
          double measured = curve_ ? curve_->nearest(x_, y_) : 0.;
          progress_s_ = std::max(progress_s_, measured);
          auto p = curve_ ? curve_->at(progress_s_) : navigation::Sample{x_, y_, z_, yaw_, 0., 0.};
          const double distance = std::hypot(packet_->goal.x - x_, packet_->goal.y - y_);
          if (distance <= arrival_enter_radius_) arrival_zone_ = true;
          if (distance >= effective_arrival_exit_radius()) arrival_zone_ = false;
          const bool at_goal = arrival_zone_;
          const auto end = curve_ ? curve_->samples.back() : p;
          const bool terminal = std::hypot(end.x - packet_->goal.x, end.y - packet_->goal.y) <= .12;
          if (terminal && distance < .35 && !at_goal) p.yaw = std::atan2(packet_->goal.y - y_, packet_->goal.x - x_);

          double route_yaw = p.yaw;
          if (curve_ && curve_->length - progress_s_ > .30) {
            const auto look = curve_->at(std::min(curve_->length, progress_s_ + kTune.pivot_chord_lookahead_m));
            if (std::hypot(look.x - x_, look.y - y_) >= kTune.pivot_chord_min_dist_m)
              route_yaw = std::atan2(look.y - y_, look.x - x_);
          }
          const double yaw_error = wrap(route_yaw - yaw_);
          const bool can_pivot = legs_home();
          const bool near_goal = !at_goal && distance <= final_approach_radius_;
          // Phase 4.6.18 Fix Approach-Pivot Orbit Singularity:
          // base_link sits ~5.5 cm off the physical 4WS pivot center, so recomputing
          // atan2(goal - base_link) while rotating inside 0.14 m orbits the goal and
          // locks yaw error at ~160 deg for 24 s (dog chasing its own tail).
          // 1) Never initiate approach_pivot inside distance <= 0.14 m.
          // 2) Latch approach_pivot_target_yaw_ once upon entering approach_pivot.
          const double live_approach_heading = std::atan2(packet_->goal.y - y_, packet_->goal.x - x_);
          const double approach_heading = approach_pivot_target_yaw_.value_or(live_approach_heading);
          const double approach_err = wrap(approach_heading - yaw_);
          const bool currently_pivoting_state = (state_ == "ALIGN" || state_ == "ROTATING");
          constexpr double kDockAimTolRad = 0.08;
          const bool approach_pivot =
              near_goal && can_pivot &&
              ((currently_pivoting_state && approach_pivot_target_yaw_.has_value() &&
                std::abs(approach_err) > kDockAimTolRad) ||
               (distance > 0.14 && std::abs(wrap(live_approach_heading - yaw_)) > 0.35));
          if (approach_pivot && !approach_pivot_target_yaw_.has_value()) {
            approach_pivot_target_yaw_ = live_approach_heading;
          } else if (!approach_pivot && !currently_pivoting_state) {
            approach_pivot_target_yaw_.reset();
          }
          const double goal_yaw_gate = (state_ == "VERIFYING_ARRIVAL")
                                           ? (final_yaw_tolerance_ + kTune.arrival_yaw_hysteresis_rad)
                                           : final_yaw_tolerance_;
          const bool goal_yaw_align = at_goal && final_yaw_ && std::abs(wrap(packet_->goal_yaw - yaw_)) > goal_yaw_gate;
          const double desired = at_goal && final_yaw_ ? packet_->goal_yaw : (approach_pivot ? approach_heading : route_yaw);
          const double align_tol = at_goal && final_yaw_
                                       ? final_yaw_tolerance_
                                       : (approach_pivot ? kDockAimTolRad : kTune.mid_route_align_tol_rad);

          const std::string blocked = physical_reason_.empty() ? last_blocked_reason_ : physical_reason_;
          const bool wants_reverse_escape = is_obstruction_reason(blocked);
          if (state_ == "FINAL_APPROACH" || (state_ == "MOVING" && v_ >= min_moving_speed_)) {
            blocked_since_s_ = 0.;
            recovery_policy_.note_moving_clear();
          }
          const bool close_front_intrusion = !clear(x_, y_, yaw_, .01) ||
                                             (fast_scene_.valid() && (began - fast_scene_rx_ <= 0.35) &&
                                              !fast_scene_.clear(x_, y_, yaw_, .01));
          const bool same_failed_hit = !close_front_intrusion && is_same_failed_hit(began, .25);
          const bool can_try_reverse_now =
              can_pivot && began >= forward_detour_until_s_ && !same_failed_hit &&
              (state_ == "WAITING_FOR_REPLAN" ||
               (state_ == "WAITING_FOR_FEEDBACK" && waiting_for_corridor_clearance_)) &&
              wants_reverse_escape && !reverse_active_ && !rear_look_active_;
          const auto recovery_decision = recovery_policy_.evaluate(
              can_try_reverse_now,
              reverse_enabled_,
              history_reverse_safe(began) || scene_snapshot_.has_observed_free(),
              began,
              waiting_for_corridor_clearance_,
              close_front_intrusion,
              can_pivot);
          if (recovery_decision == navigation::RecoveryDecision::kStartReverse) {
            begin_reverse_recovery(began);
            reason = "reverse_recovery_start";
          } else if (recovery_decision == navigation::RecoveryDecision::kRearLookScan &&
                     rear_look_attempts_ < 1) {
            double target_yaw = 0.;
            int dir = 1;
            if (select_safe_rear_look_yaw(target_yaw, dir)) {
              begin_rear_look_scan(target_yaw, dir, began);
              reason = "rear_look_scan_start";
            } else {
              recovery_policy_.record_rear_look_completed(began, false);
            }
          }

          if (state_ == "REVERSING") {
            handle_reversing(can_pivot, began, v, w, reason);
          } else if (state_ == "REAR_LOOK_SCAN") {
            handle_rear_look_scan(can_pivot, began, v, w, reason);
          } else if (state_ == "SETTLING" && !suppress_pivot_oncoming) {
            handle_settling(can_pivot, at_goal, desired, align_tol, state_elapsed, began, v, w, reason);
          } else {
            const double cruise_floor = std::min(vmax_, min_moving_speed_);
            const double eff_fwd_cap = (vmax_ > min_moving_speed_ + 0.01)
                ? std::min(vmax_, std::max(active_admitted_speed(), cruise_floor))
                : std::min(vmax_, active_admitted_speed());
            const double projected_fwd = eff_fwd_cap * std::max(0., std::cos(yaw_error));
            const bool should_pivot_now = pivot_policy_.should_pivot(
                state_ == "ALIGN" || state_ == "ROTATING",
                can_pivot, at_goal, near_goal, goal_yaw_align, approach_pivot,
                start_aligned_, progress_s_, yaw_error, align_tol,
                projected_fwd, packet_->chassis_geometry[6], suppress_pivot_oncoming);
            if (should_pivot_now) {
              handle_in_place_pivot(desired, std::nullopt, /*allow_reverse_on_blocked=*/true,
                                    state_elapsed, dt, began, w, reason,
                                    /*fine_dock_pivot=*/(at_goal && final_yaw_) || approach_pivot);
            } else if (near_goal) {
              handle_final_approach(distance, dt, began, v, w, reason);
            } else if (goal_yaw_align && !can_pivot) {
              state_ = "ALIGN";
              reason = "waiting_for_leg_home_before_final_yaw";
            } else if (at_goal) {
              update_verifying_arrival(began, .01, .02, reason);
            } else if (!curve_ || hold_) {
              state_ = "WAITING_FOR_REPLAN";
              reason = "station position changed; SCAN trajectory required";
              request_replan();
            } else {
              handle_cruise_moving(p, distance, route_yaw, align_tol, terminal, can_pivot, oncoming_threat, dt, began,
                                   v, w, v_before_scale, safety_reductions, reason);
            }
            if ((state_ == "ALIGN" || state_ == "ROTATING") && std::abs(wrap(desired - yaw_)) <= align_tol) {
              state_ = "SETTLING";
              settle_since_ = 0.;
              settle_enter_s_ = began;
              v = w = 0.;
              reason = "settling_after_rotation";
            }
          }
          if (w != 0 && v == 0) {
            double feasible = 0.;
            if (model_limited(0., w, feasible) && std::abs(feasible) > .01) {
              w = feasible;
            } else {
              w = 0;
              state_ = "WAITING_FOR_STEERING";
              reason = "native wheel model rejected rotation at all feasible rates";
            }
          }
        }
      }
    }

    if (waiting_for_corridor_clearance_) {
      const bool active = enabled_ && !paused_ && !manual_ && !estop_ && dec_ == 0 && !finished_;
      const bool checked_turn = state_ == "ROTATING" && std::abs(w) > 1e-4 && curve_ &&
                                clear_curve(*curve_, progress_s_, std::min(curve_->length, progress_s_ + .4));
      const bool can_resume = active && ready && !reverse_replan_pending_ && (v > 0. || checked_turn);
      const int64_t scene_ns = packet_ ? rclcpp::Time(packet_->scene_stamp).nanoseconds() : 0;
      const int64_t scan_ns = packet_ ? rclcpp::Time(packet_->rotation_stamp).nanoseconds() : 0;
      if (!can_resume) {
        reset_clearance_confirmation();
        corridor_gate_.reset_clear_progress(scene_ns, scan_ns);
      }
      if (can_resume && forward_clearance_confirmed(v, w, began)) {
        waiting_for_corridor_clearance_ = false;
        corridor_gate_.reset();
        clearance_candidate_.reset();
        forward_clearance_rejection_.reset();
        braking_comparison_.reset();
        safety_hold_reason_.clear();
        blocked_since_s_ = 0.;
        forward_detour_until_s_ = 0.;
      } else if (active && ready && state_ != "VERIFYING_ARRIVAL" &&
                 state_ != "SAFETY_HOLD" && state_ != "REVERSING" && state_ != "REAR_LOOK_SCAN") {
        v = w = 0.;
        execution_time_ = execution_time_before_tick;
        state_ = "WAITING_FOR_REPLAN";
        reason = can_resume ? "confirming_corridor_clearance" : "forward_corridor_blocked";
        safety_hold_reason_ = can_resume ? "confirming_corridor_clearance" : "forward_corridor_blocked";
        // Phase 4.6.2: Do NOT spam request_replan() while can_resume == true!
        // Replacing a curve that is already passing safety confirmation resets
        // clear_scene_frames_ and causes endless confirming_corridor_clearance churn.
        if (!can_resume) {
          request_replan();
        }
      }
    }

    if (state_ == "MOVING" && v > 0.) {
      recovery_policy_.update_forward_progress(x_, y_);
    }
    if (state_ == "MOVING" && v > 0. && reverse_progress_anchor_) {
      const auto& start = *reverse_progress_anchor_;
      const double along = (x_ - start.x) * std::cos(start.yaw) + (y_ - start.y) * std::sin(start.yaw);
      if (along >= kTune.reverse_budget_reset_forward_m) {
        reverse_progress_anchor_.reset();
        reverse_attempts_ = recovery_policy_.recent_attempts(began);
        anti_lock_resets_ = 0;
        rear_look_attempts_ = 0;
        has_last_reverse_hit_ = false;
      }
    }
    if (!std::isfinite(v) || !std::isfinite(w)) v = w = 0.;
    const double v_limit = std::min(vmax_, kHardMaxLinearMps);
    const double w_limit = std::min(wmax_, kHardMaxAngularRadps);
    v = std::clamp(v, -v_limit, v_limit);
    w = std::clamp(w, -w_limit, w_limit);
    v_ = v;
    w_ = w;
    if (state_ == "WAITING_FOR_REPLAN" && reason != "reverse_not_safe") last_blocked_reason_ = reason;
    record_history(began);
    transition_to(state_, began);

    auto add_limit = [&](const char* r) {
      if (!speed_limit_sources.empty()) speed_limit_sources += ",";
      speed_limit_sources += r;
    };
    if (speed_safety_scale_enabled_ && steering_scale_ < .999) add_limit("steering_scale");
    if (arc_rollout_active_) add_limit("lattice_4ws");
    if (fast_cloud_active_) add_limit("fast_cloud");
    if (dynamic_yield_active_) add_limit("dynamic_yield");
    if (speed_yield_active_) add_limit("speed_yield");
    if (cbf_active_) add_limit("cbf");
    if (safety_reductions > 0) add_limit("collision_reduction");
    if (admitted_speed_ > 0. && admitted_speed_ < vmax_ - .001) add_limit("admitted_speed");
    if (state_ == "FINAL_APPROACH") add_limit("final_approach");
    if (v_before_scale > 0. && v < v_before_scale - 1e-4) add_limit("downstream_scale");
    if (!speed_safety_scale_enabled_) add_limit("speed_safety_disabled");
    if (speed_limit_sources.empty()) speed_limit_sources = "none";

    if (!manual_ && !dry_) {
      geometry_msgs::msg::Twist out;
      out.linear.x = v;
      out.angular.z = w;
      cmd_->publish(out);
    }
    const double cost = (steady() - began) * 1000.;
    max_cost_ = std::max(max_cost_, cost);
    if (began - status_at_ >= .1) {
      status_at_ = began;
      publish_status_and_path(began, cost, v, w, v_before_scale, safety_reductions, speed_limit_sources, ready, reason);
    }
  }

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr display_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rmw_gid_t own_gid_{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Publisher<Progress>::SharedPtr progress_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr reached_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr replan_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr observe_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_, odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_, enable_sub_, pause_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr speed_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr dec_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr health_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<Packet>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  std::vector<std::array<double, 2>> global_guide_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dynamic_tracks_sub_;
  std::vector<navigation::DynamicObstacleTrack> dynamic_tracks_;
  double dynamic_tracks_rx_ = -100.0;
  std::unordered_map<int64_t, double> dynamic_track_seen_s_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr fast_cloud_sub_;
  navigation::SceneSnapshot fast_scene_;
  double fast_scene_rx_ = -100.0;
  rclcpp::TimerBase::SharedPtr timer_;
  navigation::SceneSnapshot scene_snapshot_;
  navigation::PivotHysteresisPolicy pivot_policy_;
  navigation::ForwardSafetyEvaluator safety_evaluator_;
  navigation::CorridorClearanceGate corridor_gate_;
  navigation::ObstructionRecoveryPolicy recovery_policy_;
  navigation::FourWsSmoothFilter smooth_4ws_;
  navigation::FourWsLatticePlanner lattice_planner_;
  navigation::PlanarCbfFilter cbf_filter_;
  bool cbf_enabled_ = true;
  bool cbf_active_ = false;
  bool arc_rollout_active_ = false;
  bool dynamic_yield_active_ = false;
  bool fast_cloud_active_ = false;
  bool speed_yield_active_ = false;
  double lattice_active_since_ = 0.0;
  double planned_clear_since_s_ = 0.0;
  std::shared_ptr<navigation::Curve> curve_;
  Packet::ConstSharedPtr packet_;
  Json health_, packet_rejection_ = Json::object();
  wheel_control::WheelArray q_{}, qd_{};
  std::array<double, 4> joint_rx_{};
  std::array<int64_t, 4> joint_stamp_{};
  bool speed_safety_scale_enabled_ = true;
  uint64_t timed_goal_ = 0;
  StageTiming goal_latency_;
  bool leg_gate_enabled_ = true;
  double leg_home_tolerance_ = .05;
  double leg_rx_ = -1.;
  double low_speed_scrub_guard_s_ = 1.0;
  double low_speed_since_ = 0.;
  double min_moving_speed_ = .05;
  int pivot_dir_ = 0;
  double pivot_entry_yaw_ = 0., last_pivot_exit_s_ = -100.;
  std::array<double, 2> last_pivot_exit_xy_ = {0., 0.};
  int last_pivot_dir_ = 0;
  std::array<double, 2> low_speed_anchor_xy_{};
  double low_speed_anchor_yaw_ = 0., measured_forward_v_ = 0.;
  double final_approach_radius_ = .50, final_approach_stop_ = .05, final_approach_speed_ = .08;
  double arrival_enter_radius_ = .05, arrival_exit_radius_ = .07;
  bool expected_yaw_enabled_ = false;
  double expected_yaw_ = 0., expected_yaw_tol_ = .07;
  double settle_enter_s_ = 0.;
  double watchdog_feedback_s_ = 3.0, watchdog_replan_s_ = 3.0, watchdog_steering_s_ = 2.0, watchdog_align_s_ = 5.0;
  std::string safety_hold_reason_;
  double safety_release_since_ = 0.;
  bool final_approach_active_ = false;
  double final_approach_best_ = 1e9, final_approach_bad_since_ = 0.;
  bool reverse_enabled_ = true, reverse_active_ = false, reverse_require_observed_ = true, reverse_use_history_ = true;
  bool rear_look_active_ = false;
  int rear_look_dir_ = 0;
  double rear_look_target_yaw_ = 0., rear_look_start_s_ = 0., rear_look_dwell_since_ = 0.;
  int reverse_attempts_ = 0, reverse_max_attempts_ = 2, anti_lock_resets_ = 0;
  double reverse_history_age_s_ = 10.0;
  struct HistoryPose { double x, y, yaw, t; };
  std::deque<HistoryPose> history_;
  std::optional<HistoryPose> reverse_progress_anchor_;
  std::optional<ForwardClearanceRejection> forward_clearance_rejection_;
  std::optional<BrakingComparison> braking_comparison_;
  std::optional<ClearanceCandidate> clearance_candidate_;
  bool waiting_for_corridor_clearance_ = false;
  double forward_detour_until_s_ = 0.;
  double last_reverse_hit_x_ = 0., last_reverse_hit_y_ = 0., last_reverse_hit_s_ = -100.;
  double last_liveness_reset_s_ = -100.;
  double last_speed_cap_s_ = -100.;
  bool has_last_reverse_hit_ = false;
  int clear_scene_frames_ = 0;
  double clear_since_s_ = 0., last_braking_comparison_s_ = 0.;
  int64_t clear_scene_stamp_ = 0, clear_scan_stamp_ = 0;
  int64_t first_clear_scene_stamp_ = 0, first_clear_scan_stamp_ = 0;
  double reverse_speed_ = .08, reverse_distance_ = 1.50, reverse_timeout_ = 15.0;
  double reverse_start_x_ = 0., reverse_start_y_ = 0., reverse_start_s_ = 0., reverse_cooldown_until_ = 0.;
  double reverse_target_dist_ = 0.40;
  double progress_anchor_x_ = 0., progress_anchor_y_ = 0., progress_anchor_yaw_ = 0., progress_anchor_s_ = 0., blocked_since_s_ = 0.;
  std::string last_blocked_reason_, last_state_;
  double state_since_ = 0.;
  double last_valid_trajectory_rx_ = 0.;
  int64_t last_valid_trajectory_stamp_ = 0;
  double last_new_revision_rx_ = 0.;
  int64_t safety_hold_revision_ = -1;
  double last_trajectory_response_rx_ = 0.;
  int64_t last_trajectory_response_stamp_ = 0;
  std::vector<std::string> leg_home_names_;
  std::vector<double> leg_home_positions_;
  std::unordered_map<std::string, double> leg_positions_;
  bool coordinate_fault_ = false, hold_ = false, arrival_zone_ = false, latest_packet_valid_ = false;
  bool enabled_ = false, dry_ = false, manual_ = false, estop_ = false, finished_ = false, arrived_ = false;
  bool have_pose_ = false, final_yaw_ = false, expected_ = false, follow_updates_ = false, paused_ = false, start_aligned_ = false;
  bool adopt_next_valid_curve_ = false, reverse_replan_pending_ = false;
  double reverse_replan_since_s_ = 0.;
  int rear_look_attempts_ = 0;
  int dec_ = 0;
  uint64_t goal_ = 0;
  int64_t revision_ = -1, pose_stamp_ = 0, odom_stamp_ = 0, arrival_stamp_ = 0;
  double x_ = 0, y_ = 0, z_ = 0, yaw_ = 0, v_ = 0, w_ = 0, vmax_, wmax_, accel_, expected_x_, expected_y_;
  double progress_s_ = 0, execution_time_ = 0, packet_rx_ = 0, pose_rx_ = 0, odom_rx_ = 0, health_rx_ = 0;
  std::atomic<bool> exit_requested_{false};
  bool static_drift_hold_ = false;
  int64_t static_drift_recovered_ns_ = 0;
  double measured_v_ = 0, measured_w_ = 0, travel_ = 0;
  double last_manual_ = -100, last_tick_ = 0, status_at_ = 0, replan_at_ = 0, arrival_since_ = 0, max_cost_ = 0;
  double steering_scale_ = 1., admitted_speed_ = 0., final_yaw_tolerance_ = 0.10472, settle_since_ = 0.;
  double last_steer_err_rad_ = 0.;
  std::optional<double> approach_pivot_target_yaw_;
  bool lattice_cache_valid_ = false;
  double lattice_cache_at_ = 0.;
  double last_oncoming_threat_s_ = 0.;
  navigation::FourWsLatticeCmdResult lattice_cached_ro_{};
  navigation::ArrivalSettlePolicy arrival_settle_policy_;
  std::mutex state_mtx_;
  rclcpp::CallbackGroup::SharedPtr sub_cb_group_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
  std::string physical_reason_, terminal_reason_, map_id_, feedback_reason_, task_, state_ = "DISABLED";
};

static volatile std::sig_atomic_t stop_requested = 0;
static void request_stop(int) { stop_requested = 1; }

int main(int argc, char** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  try {
    auto node = std::make_shared<NavigationController>();
    // Phase 4.6.4: 2-thread MultiThreadedExecutor with separate subscription & timer
    // callback groups permanently eliminates SingleThreadedExecutor timer starvation!
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });
    while (rclcpp::ok() && !stop_requested && !node->exit_requested()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    executor.cancel();
    if (spin_thread.joinable()) spin_thread.join();
    node->stop();
    executor.remove_node(node);
  } catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
