# -*- coding: utf-8 -*-
"""Process-shared AppState container and log/quaternion helpers for N-01 SLAM GUI."""

from __future__ import annotations

import builtins
import math
import os
import queue
import threading
import time
from collections import deque

import numpy as np

from gui_config import TRAIL_MAX
from motion_feedback import MotionFeedback
from n01_live_navigation.task_status import NavigationTaskView

_DESK_LOG_NOISE = (
    'mapping_lite[icp]', 'mapping_lite[scan]', 'mapping_lite[cloud_map]',
    'mapping_scan_counts', 'pose_forward_stats', 'status_forward_stats',
    'lidar_cloud_preprocess', 'complementary_filter', 'octomap',
)


def _keep_desk_line(line: str) -> bool:
    low = (line or '').lower()
    if any(tag in low for tag in ('[warn]', '[error]', '[fatal]', 'error:', 'failed')):
        return True
    return not any(tag in line for tag in _DESK_LOG_NOISE)


def walk(x, y, z, w) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class AppState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.pose_stamp_age_at_rx = None
        self.pose_stamp_ns = 0
        self.pose_revision = 0
        self.render_rev = 0
        self.pose_snapshot = None
        self.odom_snapshot = None
        self.joint_snapshot = None
        self.recv_t: dict[str, float] = {
            k: 0.0 for k in
            ("loc_status", "mapping_status", "pose", "loc_map", "cloud_map",
             "input_cloud", "input_cloud_vendor", "nav_static", "nav_dynamic", "nav_ready",
             "goal_status", "nav_health", "plan_path", "feasibility", "global_path",
             "scan_body_pose", "scene_status")
        }
        self.rate_win: dict[str, list[float]] = {}
        self.loc = {
            "session": "—", "map_loaded": None, "reloc_ok": None,
            "reloc_fitness": None, "map_path": "—",
        }
        self.mapping = {"session": "—", "save_dir": "—"}
        self.fast_lio_relocalization: dict = {}
        self.input_cloud = None
        self.input_cloud_source = ""
        self.pose = None
        self.control_pose = None
        self.ground_model = None
        self.pose_z = None
        self.pose_frame = ""
        self.pose_child_frame = ""
        self.body_root_model_ready = None
        self.trail: deque[tuple[float, float, float]] = deque(maxlen=TRAIL_MAX)
        self.loc_pts: np.ndarray | None = None
        self.loc_seq = 0
        self.loc_map_frame = ""
        self.loc_map_revision = 0
        self.loc_map_rejected_count = 0
        self.loc_map_last_rejected_frame = ""
        self.cloud_pts: np.ndarray | None = None
        self.cloud_seq = 0
        self.robot_projection = None
        self.robot_projection_error = '等待运行中的URDF'
        self.projection_joints = {}
        self.projection_joint_times = {}
        self.projection_seq = 0
        self.body_tilt = (0., 0.)
        self.nav_inflated_pts = None
        self.nav_inflated_seq = 0
        self.live_pts = None
        self.live_seq = 0
        self.scan_body_pose = None
        self.scan_body_stamp_ns = 0
        self.scan_stamp_ns = 0
        self.scan_pose_skew_ms = None
        self.nav_static_pts: np.ndarray | None = None
        self.nav_dyn_pts: np.ndarray | None = None
        self.nav_scan_stamp_ns = 0
        self.nav_fused_pts = None
        self.nav_risk_pts = None
        self.nav_risk_seq = 0
        self.ref_grid = None
        self.live_grid = None
        self.grid_seq = 0
        self.search_grid = None
        self.mapping_floor_cells = set()
        self.nav_map_seq = 0
        self.nav_ready = None
        self.nav_speed_mps = .4
        self.motion_feedback = MotionFeedback()
        self.navigation_task = NavigationTaskView()
        self.motion_events = queue.Queue()
        self.motion_result = "尚未执行"
        self.goal_status: dict = {}
        self.nav_health: dict = {}
        self.readiness: dict = {}
        self.feasibility: dict = {}
        self.scene_status: dict = {}
        self.scene_low_inlier_since = None
        self.scene_drift_event_monotonic = None
        self.scene_last_drift_events = 0
        self.external_goal_yaw = None
        self.goal_target: tuple[float, float] | None = None
        self.goal_failed = False
        self.plan_goal_distance: float | None = None
        self.plan_xy: list[tuple[float, float]] = []
        self.plan_pts = 0
        self.plan_frame = ""
        self.plan_seq = 0
        self.plan_active = False
        self.plan_stale = False
        self.plan_pending = False
        self.plan_goal_ns = 0
        self.plan_success_ns = 0
        self.plan_success_stamp_ns = 0
        self.goal_seq = 0
        self.global_xy: list[tuple[float, float]] = []
        self.global_pts = 0
        self.global_seq = 0
        self.global_frame = ""
        self.global_active = False
        self.global_stale = False
        self.global_pending = False
        self.global_success_ns = 0
        self.global_goal_distance: float | None = None
        self.ros_ready = False
        self.ros_error = ""
        self.cmdq: queue.Queue = queue.Queue()
        self.pending_initialpose = None
        self.pending_goal = None
        self.log_q: queue.Queue = queue.Queue()
        self.loc_node_up = False
        self.map_node_up = False
        self.node_rows: list[dict] = []
        self.dup_groups: list[str] = []
        self.topic_pubs: dict[str, list[str]] = {}
        self.census_at = 0.0

    def mark_render_dirty(self) -> int:
        """Advance the process-wide display revision after a visual change.

        Callers already serialize state writes with ``lock``.  Keeping the
        increment beside the mutation makes the display snapshot contract
        explicit and avoids timer-driven redraws when nothing changed.
        """
        self.render_rev += 1
        return self.render_rev

    def recv(self, key: str) -> None:
        now = time.monotonic()
        with self.lock:
            self.recv_t[key] = now
            ts = self.rate_win.setdefault(key, [])
            ts.append(now)
            if len(ts) > 64:
                self.rate_win[key] = [t for t in ts if now - t <= 2.0]

    def age_of(self, key: str) -> float | None:
        with self.lock:
            t = self.recv_t.get(key, 0.0)
        return None if t == 0.0 else time.monotonic() - t

    def rate_of(self, key: str) -> float:
        now = time.monotonic()
        with self.lock:
            ts = self.rate_win.get(key, ())
            cnt = sum(1 for t in ts if now - t <= 2.0)
        return cnt / 2.0

    def clear_path_display(self) -> None:
        self.plan_xy = []
        self.plan_pts = 0
        self.plan_active = False
        self.plan_stale = False
        self.plan_seq += 1
        self.global_xy = []
        self.global_pts = 0
        self.global_active = False
        self.global_stale = False
        self.global_seq += 1
        self.mark_render_dirty()

    def clear_task_display(self) -> None:
        self.plan_xy = []
        self.plan_pts = 0
        self.plan_frame = ""
        self.plan_active = False
        self.plan_stale = False
        self.plan_pending = False
        self.plan_success_ns = 0
        self.plan_success_stamp_ns = 0
        self.plan_seq += 1
        self.global_xy = []
        self.global_pts = 0
        self.global_frame = ""
        self.global_active = False
        self.global_stale = False
        self.global_pending = False
        self.global_success_ns = 0
        self.global_seq += 1
        self.goal_failed = False
        self.goal_target = None
        self.external_goal_yaw = None
        self.plan_goal_distance = None
        self.global_goal_distance = None
        self.plan_goal_ns = 0
        self.motion_feedback = MotionFeedback()
        self.motion_result = "尚未执行"
        if isinstance(getattr(self, "feasibility", None), dict):
            self.feasibility.pop("failure_context", None)
        self.mark_render_dirty()


def get_shared_state() -> AppState:
    reg = getattr(builtins, "_N01_SLAM_GUI_PROCESS_STATE_REGISTRY", None)
    if not isinstance(reg, dict) or reg.get("pid") != os.getpid():
        reg = {"pid": os.getpid(), "state": AppState()}
        setattr(builtins, "_N01_SLAM_GUI_PROCESS_STATE_REGISTRY", reg)
    return reg["state"]
