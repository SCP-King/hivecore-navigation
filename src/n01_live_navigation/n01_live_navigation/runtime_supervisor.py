"""Read-only runtime supervisor for localization, static map and SCAN readiness."""
import json
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import Vector3Stamped
from scan_planner_msgs.msg import Bspline

from .core import stamped_data_is_fresh
from .pose_policy import control_pose_fresh
from .localization_health import OVERLAY_FRESH_S, active_static_pcd_drift
from .lifecycle import run_node_gracefully


class LiveRuntimeSupervisor(Node):
    def __init__(self):
        super().__init__("n01_live_runtime_supervisor")
        self.declare_parameter("max_body_pose_age_s", 3.0)
        self.declare_parameter("max_body_pose_rx_age_s", 3.0)
        self.declare_parameter("max_dynamic_diagnostic_age_s", 3.0)
        self.declare_parameter(
            "block_on_static_pcd_drift",
            True,
            ParameterDescriptor(description=(
                "Block navigation while a fresh static-overlay status reports an active "
                "posterior drift freeze with low inlier overlap. The block clears on the "
                "first recovered status (freeze released or healthy overlap).")),
        )
        self.declare_parameter("status_topic", "/n01/live_navigation/readiness")
        self.declare_parameter("static_ready_topic", "/grid_map/static_overlay_ready")
        self.declare_parameter("body_pose_topic", "/body_pose")
        self.declare_parameter("tf_topic", "/tf")
        self.declare_parameter("timings_topic", "/mapping_processing_timings")
        self.max_body_age = float(self.get_parameter("max_body_pose_age_s").value)
        self.max_body_rx_age = float(self.get_parameter("max_body_pose_rx_age_s").value)
        self.max_dynamic_diagnostic_age = float(
            self.get_parameter("max_dynamic_diagnostic_age_s").value)
        self.static_pcd_drift_active = False
        self.block_on_static_pcd_drift = bool(
            self.get_parameter("block_on_static_pcd_drift").value)
        if not (
            0.1 <= self.max_body_age <= 5.0
            and 0.1 <= self.max_body_rx_age <= 5.0
            and 0.1 <= self.max_dynamic_diagnostic_age <= 5.0
        ):
            raise ValueError("runtime supervisor age bounds invalid")

        self.bridge = {}
        self.bridge_rx_monotonic = None
        self.static_ready = False
        self.static_overlay_status = {"status": "WAITING_FOR_STATIC_OVERLAY_STATUS"}
        self.static_overlay_rx_monotonic = None
        self.body_stamp_ns = None
        self.body_rx_monotonic = None
        self.map_tf_stamp_ns = None
        self.tf_intervals = deque(maxlen=20)
        self.last_tf_stamp_ns = None
        self.timings = None
        self.timings_stamp_ns = None
        self.timings_rx_monotonic = None
        self.robot_feasibility = {}
        self.robot_feasibility_rx_monotonic = None
        self.dynamic_obstacle = {}
        self.dynamic_obstacle_rx_monotonic = None
        self.planner_rx_monotonic = None
        self.planner_traj_id = None
        self.last_health = {}
        self.last_logged_blocker_signature = None
        self.last_diagnostic_log_monotonic = 0.0

        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            String, self.get_parameter("status_topic").value, self.on_bridge, 10)
        self.create_subscription(
            Bool, self.get_parameter("static_ready_topic").value, self.on_static, latched)
        self.create_subscription(
            String, "/grid_map/static_overlay_status", self.on_static_overlay_status, latched)
        self.create_subscription(
            Odometry, self.get_parameter("body_pose_topic").value,
            self.on_body_pose, qos_profile_sensor_data)
        self.create_subscription(
            TFMessage, self.get_parameter("tf_topic").value, self.on_tf, tf_qos)
        self.create_subscription(
            Vector3Stamped, self.get_parameter("timings_topic").value,
            self.on_timings, 10)
        self.create_subscription(
            String, "/n01/live_navigation/hive2_feasibility", self.on_robot_feasibility, 10)
        self.create_subscription(
            String, "/n01/live_navigation/dynamic_obstacle_status",
            self.on_dynamic_obstacle_status, 10)
        self.create_subscription(
            Bspline, "/planning/bspline", self.on_planner_trajectory, 10)
        self.ready_pub = self.create_publisher(
            Bool, "/n01/live_navigation/navigation_ready", 10)
        self.health_pub = self.create_publisher(
            String, "/n01/live_navigation/system_health", 10)
        self.create_timer(0.25, self.publish_health)

    def on_bridge(self, msg):
        self.bridge_rx_monotonic=time.monotonic()
        try:
            self.bridge = json.loads(msg.data)
            if not isinstance(self.bridge,dict):raise ValueError("bridge status must be object")
        except (ValueError, TypeError):
            self.bridge = {"status": "INVALID_BRIDGE_STATUS"}

    def on_static(self, msg):
        self.static_ready = bool(msg.data)

    def on_static_overlay_status(self, msg):
        now = time.monotonic()
        try:
            self.static_overlay_status = json.loads(msg.data)
            if not isinstance(self.static_overlay_status, dict):
                raise ValueError("static overlay status must be object")
        except (ValueError, TypeError):
            self.static_overlay_status = {
                "status": "INVALID_STATIC_OVERLAY_STATUS", "raw": msg.data}
        self.static_overlay_rx_monotonic = now

    def on_body_pose(self, msg):
        self.body_stamp_ns = (
            int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec))
        self.body_rx_monotonic = time.monotonic()

    def on_tf(self, msg):
        for transform in msg.transforms:
            parent = transform.header.frame_id.lstrip("/")
            child = transform.child_frame_id.lstrip("/")
            if parent == "map" and child == "base_link":
                stamp_ns = (
                    int(transform.header.stamp.sec) * 1000000000
                    + int(transform.header.stamp.nanosec))
                if self.last_tf_stamp_ns is not None and stamp_ns > self.last_tf_stamp_ns:
                    self.tf_intervals.append((stamp_ns - self.last_tf_stamp_ns) / 1e9)
                self.last_tf_stamp_ns = stamp_ns
                self.map_tf_stamp_ns = stamp_ns

    def on_timings(self, msg):
        self.timings = [float(msg.vector.x), float(msg.vector.y), float(msg.vector.z)]
        self.timings_stamp_ns = (
            int(msg.header.stamp.sec) * 1000000000 + int(msg.header.stamp.nanosec))
        self.timings_rx_monotonic = time.monotonic()

    def on_robot_feasibility(self, msg):
        try:
            self.robot_feasibility = json.loads(msg.data)
        except (ValueError, TypeError):
            self.robot_feasibility = {"status": "INVALID_ROBOT_FEASIBILITY"}
        self.robot_feasibility_rx_monotonic = time.monotonic()

    def on_dynamic_obstacle_status(self, msg):
        try:
            self.dynamic_obstacle = json.loads(msg.data)
        except (ValueError, TypeError):
            self.dynamic_obstacle = {"status": "INVALID_DYNAMIC_OBSTACLE_STATUS"}
        self.dynamic_obstacle_rx_monotonic = time.monotonic()

    def on_planner_trajectory(self, msg):
        self.planner_rx_monotonic = time.monotonic()
        self.planner_traj_id = int(msg.traj_id)

    def publish_health(self):
        now_ns = self.get_clock().now().nanoseconds
        now_mono = time.monotonic()
        body_stamp_age = (
            (now_ns - self.body_stamp_ns) / 1e9 if self.body_stamp_ns is not None else None)
        body_rx_age = (
            now_mono - self.body_rx_monotonic if self.body_rx_monotonic is not None else None)
        tf_age = (
            (now_ns - self.map_tf_stamp_ns) / 1e9 if self.map_tf_stamp_ns is not None else None)
        tf_rate = (
            1.0 / (sum(self.tf_intervals) / len(self.tf_intervals))
            if self.tf_intervals and sum(self.tf_intervals) > 0 else None)
        timings_age = (
            (now_ns - self.timings_stamp_ns) / 1e9 if self.timings_stamp_ns is not None else None)

        bridge_status_fresh=(self.bridge_rx_monotonic is not None
            and 0<=now_mono-self.bridge_rx_monotonic<=1.5)
        bridge_ready = (bridge_status_fresh and
            self.bridge.get("status") == "LIVE_SCAN_INPUTS_READY"
            and self.bridge.get("localization_status_fresh") is True
            and self.bridge.get("robot_pose_receive_fresh") is True
            and self.bridge.get("odom_receive_fresh") is True
            and self.bridge.get("motion_compensation_ready") is True
            and self.bridge.get("sensor_extrinsic_ready") is True
            and self.bridge.get("cloud_output_fresh") is True
        )
        body_fresh = (
            control_pose_fresh(body_stamp_age, body_rx_age,self.max_body_age,self.max_body_rx_age)
        )
        dynamic_age = (
            now_mono - self.dynamic_obstacle_rx_monotonic
            if self.dynamic_obstacle_rx_monotonic is not None else None)
        feasibility_age = (
            now_mono - self.robot_feasibility_rx_monotonic
            if self.robot_feasibility_rx_monotonic is not None else None)
        planner_age = (
            now_mono - self.planner_rx_monotonic
            if self.planner_rx_monotonic is not None else None)
        tf_seen = self.map_tf_stamp_ns is not None
        overlay_for_health = dict(self.static_overlay_status)
        overlay_for_health["_received_monotonic"] = self.static_overlay_rx_monotonic
        if (self.static_overlay_rx_monotonic is not None
                and now_mono - self.static_overlay_rx_monotonic <= OVERLAY_FRESH_S):
            if (overlay_for_health.get("prior_alignment_fresh", True)
                    and active_static_pcd_drift(overlay_for_health, now_mono, require_low_inlier=True)):
                self.static_pcd_drift_active = True
            elif (overlay_for_health.get("prior_alignment_fresh") is True
                  and overlay_for_health.get("posterior_write_frozen") is False):
                # GridMap owns recovery hysteresis. Improved overlap while the
                # map remains frozen cannot release an existing motion hold.
                self.static_pcd_drift_active = False
        static_pcd_drift_detected = self.static_pcd_drift_active
        blockers = []
        if not bridge_status_fresh:
            blockers.append("bridge_status_missing_or_stale")
        if self.bridge.get("localization_status_fresh") is not True:
            blockers.append("localization_status_missing_or_stale")
        if self.bridge.get("robot_pose_receive_fresh") is not True:
            blockers.append("global_robot_pose_missing_or_stale")
        if self.bridge.get("pose_scan_anchor_available") is not True:
            blockers.append("global_robot_pose_anchor_outside_scan_time_budget")
        if self.bridge.get("odom_receive_fresh") is not True:
            blockers.append("local_odometry_missing_or_stale")
        if self.bridge.get("motion_compensation_ready") is not True:
            blockers.append("scan_motion_compensation_not_ready")
        if self.bridge.get("sensor_extrinsic_ready") is not True:
            blockers.append("lidar_body_extrinsic_not_ready")
        if self.bridge.get("cloud_output_fresh") is not True:
            blockers.append("map_cloud_output_missing_or_stale")
        if not self.static_ready:
            blockers.append("static_pcd_overlay_not_ready_in_current_window")
        if not body_fresh:
            blockers.append("body_pose_missing_or_stale")
        if static_pcd_drift_detected and self.block_on_static_pcd_drift:
            blockers.append("static_pcd_drift_detected")
        if not bridge_ready and not blockers:
            blockers.append("live_localization_or_scan_bridge_not_ready")
        # A direct map->base_link TF edge is optional: the vendor's
        # /robot_pose Odometry is the global pose source. The bridge only marks
        # itself ready after odometry-assisted scan-time pose compensation and
        # body<-LiDAR extrinsic lookup both succeed.
        navigation_ready = not blockers
        stage_b_ready = bool(navigation_ready and self.static_ready)
        dynamic_receive_fresh = (
            dynamic_age is not None
            and 0.0 <= dynamic_age <= self.max_dynamic_diagnostic_age)
        dynamic_stamp_fresh, dynamic_stamp_age = stamped_data_is_fresh(
            self.dynamic_obstacle.get("cloud_stamp_ns"),
            now_ns,
            self.max_dynamic_diagnostic_age,
        )
        dynamic_fresh = bool(dynamic_receive_fresh and dynamic_stamp_fresh)
        dynamic_status = self.dynamic_obstacle.get("status", "WAITING")
        dynamic_status_valid = dynamic_status in (
            "NO_UNMATCHED_CLUSTERS", "CANDIDATES_AVAILABLE")
        scene_diagnostics_ready = bool(dynamic_fresh and dynamic_status_valid)
        planner_fresh = planner_age is not None and 0.0 <= planner_age <= 1.0
        feasibility_fresh = feasibility_age is not None and 0.0 <= feasibility_age <= 1.0
        stage_c_ready = bool(
            feasibility_fresh
            and self.robot_feasibility.get("status") in ("NECESSARY_CONDITIONS_PASS", "ROTATION_STAGE_READY")
            and self.robot_feasibility.get("candidate_review_ready") is True
        )
        stages = {
            "A_localization_and_goal_gate": {
                "status": "READY" if navigation_ready else "BLOCKED",
                "ready": bool(navigation_ready),
                "navigation_ready": bool(navigation_ready),
                "blockers": list(blockers),
            },
            "B_static_dynamic_map_and_scan_planning": {
                "status": "READY_FOR_PLANNING" if stage_b_ready else "BLOCKED",
                "ready": stage_b_ready,
                "static_overlay_ready": bool(self.static_ready),
                "static_overlay_diagnostic": self.static_overlay_status,
                "native_scan_cloud_input": "/cloud",
                "dynamic_tracker_status": dynamic_status,
                "dynamic_tracker_age_s": dynamic_age,
                "dynamic_tracker_fresh": bool(dynamic_fresh),
                "dynamic_tracker_receive_fresh": bool(dynamic_receive_fresh),
                "dynamic_tracker_stamp_age_s": dynamic_stamp_age,
                "dynamic_tracker_max_age_s": self.max_dynamic_diagnostic_age,
                "dynamic_tracker_status_valid": bool(dynamic_status_valid),
                "dynamic_tracker_review_required": bool(
                    dynamic_status == "CANDIDATES_AVAILABLE"),
                "dynamic_tracker_role": "VISUALIZATION_ONLY",
                "scene_diagnostics_ready": scene_diagnostics_ready,
                "scene_diagnostics_blockers": (
                    [] if scene_diagnostics_ready else [
                        "dynamic_obstacle_status_missing_stale_or_invalid"]),
                "planner_candidate_received": bool(planner_fresh),
                "planner_candidate_status": (
                    "FRESH" if planner_fresh
                    else "WAITING_FOR_GOAL_OR_PLANNER_OUTPUT"
                    if planner_age is None else "STALE"),
                "planner_candidate_age_s": planner_age,
                "planner_trajectory_id": self.planner_traj_id,
                "planner_is_native_scan": True,
            },
            "C_hive2_candidate_kinematics": {
                "status": (
                    "CANDIDATE_REVIEW_READY" if stage_c_ready
                    else self.robot_feasibility.get("status", "WAITING_FOR_TRAJECTORY")
                ),
                "ready_for_review": stage_c_ready,
                "candidate_only": True,
                "feasibility_age_s": feasibility_age,
                "feasibility": self.robot_feasibility,
                "execution_authorized": False,
            },
            "D_physical_safety_acceptance": {
                "status": "NOT_AUTHORIZED",
                "execution_authorized": False,
                "actuator_output": "DISABLED",
                "safety_authorization": "NEVER",
                "required_physical_acceptance": [
                    "emergency_stop_chain_verified",
                    "communication_loss_stop_verified",
                    "localization_loss_stop_verified",
                    "dynamic_obstacle_stop_verified",
                    "manual_takeover_verified",
                    "wheel_controller_mapping_verified",
                    "wheel_contact_geometry_verified",
                    "collision_envelope_verified",
                    "braking_distance_verified",
                ],
            },
        }
        bridge_summary_keys = (
            "status", "localization_status", "localization_status_fresh",
            "robot_pose_contract", "robot_pose_receive_fresh",
            "robot_pose_receive_age_s", "robot_pose_stamp_age_s",
            "robot_pose_stamp_progress_age_s", "robot_pose_last_error",
            "robot_pose_publisher_count", "robot_pose_multiple_publisher_endpoints",
            "pose_scan_anchor_available", "pose_scan_alignment", "pose_scan_skew_s",
            "odom_contract", "odom_receive_fresh", "odom_receive_age_s",
            "odom_stamp_age_s", "odom_last_error",
            "motion_compensation_ready", "motion_compensation_error",
            "sensor_extrinsic_ready", "last_tf_error",
            "cloud_output_fresh", "cloud_output_age_s", "latest_scan_lag_s",
            "body_pose_live_fresh", "body_pose_live_error",
        )
        bridge_summary = {
            key: self.bridge.get(key) for key in bridge_summary_keys
        }

        health = {
            "schema": "n01.live_system_health.v2",
            "status": "READY_FOR_GOAL_PLANNING" if navigation_ready else "BLOCKED",
            "navigation_ready": bool(navigation_ready),
            "readiness_scan_stamp_ns": self.bridge.get('readiness_scan_stamp_ns'),
            "bridge_status_receive_age_s": (now_mono-self.bridge_rx_monotonic
                if self.bridge_rx_monotonic is not None else None),
            "blockers": blockers,
            "bridge": self.bridge,
            "bridge_summary": bridge_summary,
            "static_overlay_ready": bool(self.static_ready),
            "static_overlay_diagnostic": self.static_overlay_status,
            "static_pcd_drift_detected": bool(static_pcd_drift_detected),
            "static_pcd_drift_policy": (
                "block" if self.block_on_static_pcd_drift else "report_only"),
            "body_pose_stamp_age_s": body_stamp_age,
            "body_pose_receive_age_s": body_rx_age,
            "map_base_tf_observed": bool(tf_seen),
            "map_base_tf_stamp_age_s": tf_age,
            "map_base_tf_rate_hz": tf_rate,
            "global_pose_source": self.bridge.get("robot_pose_topic"),
            "global_pose_interpolation_ready": (
                self.bridge.get("pose_scan_anchor_available") is True
                and self.bridge.get("robot_pose_receive_fresh") is True),
            "global_pose_anchor_ready": (
                self.bridge.get("pose_scan_anchor_available") is True
                and self.bridge.get("robot_pose_receive_fresh") is True),
            "global_pose_source_publisher_count": self.bridge.get(
                "robot_pose_publisher_count"),
            "global_pose_stamp_progress_age_s": self.bridge.get(
                "robot_pose_stamp_progress_age_s"),
            "odometry_motion_compensation_ready": (
                self.bridge.get("motion_compensation_ready") is True),
            "sensor_extrinsic_ready": (
                self.bridge.get("sensor_extrinsic_ready") is True),
            "vendor_processing_timings_raw_xyz": self.timings,
            "vendor_processing_timings_age_s": timings_age,
            "vendor_processing_timings_semantics": (
                "vendor-defined Vector3Stamped; raw x/y/z only, no guessed units or labels"),
            "robot_feasibility": self.robot_feasibility,
            "dynamic_obstacle_status": self.dynamic_obstacle,
            "dynamic_obstacle_status_fresh": bool(dynamic_fresh),
            "dynamic_obstacle_cloud_stamp_age_s": dynamic_stamp_age,
            "planner_candidate_fresh": bool(planner_fresh),
            "stages": stages,
            "actuator_output": "DISABLED",
            "safety_authorization": "NEVER",
        }
        blocker_signature = tuple(blockers)
        if (
            blocker_signature != self.last_logged_blocker_signature
            or now_mono - self.last_diagnostic_log_monotonic >= 5.0
        ):
            diagnostic = {
                "blockers": blockers,
                "bridge": bridge_summary,
                "body_pose_stamp_age_s": body_stamp_age,
                "body_pose_receive_age_s": body_rx_age,
                "static_overlay_ready": bool(self.static_ready),
                "static_pcd_drift_detected": bool(static_pcd_drift_detected),
            }
            if blockers:
                self.get_logger().warning(
                    "NAVIGATION BLOCKED " + json.dumps(diagnostic, sort_keys=True))
            elif static_pcd_drift_detected:
                self.get_logger().warning(
                    "NAVIGATION READY WITH STATIC-PCD DRIFT WARNING "
                    + json.dumps(diagnostic, sort_keys=True))
            else:
                self.get_logger().info(
                    "NAVIGATION READY " + json.dumps(diagnostic, sort_keys=True))
            self.last_logged_blocker_signature = blocker_signature
            self.last_diagnostic_log_monotonic = now_mono

        self.ready_pub.publish(Bool(data=bool(navigation_ready)))
        self.health_pub.publish(String(data=json.dumps(health, sort_keys=True)))
        self.last_health = health


def main(args=None):
    run_node_gracefully(LiveRuntimeSupervisor, args)


if __name__ == "__main__":
    main()
