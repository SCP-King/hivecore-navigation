#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
slam_lite_gui — slam3d lite 可视化操作台（Web GUI: nicegui + rclpy）

展示 + 显式任务调用。传感器、位姿及模型来自发布端，GUI只发布初始位姿、
导航目标及自有执行器启停信号，不发布底盘速度或关节控制，不自动启动 SLAM 节点
（"节点管理"面板需用户勾选后手动触发）。

运行前置：推荐使用同目录 run_slam_lite_gui.sh 启动；脚本会 source
/opt/slam3d_release/setup_runtime.sh，然后浏览器打开：
    http://<本机IP>:8123
"""

from __future__ import annotations

import asyncio
import atexit
import builtins
import functools
import json
import math
import os
import queue
import re
import socket
import subprocess
import sys
import traceback
import threading
import time
import uuid
from collections import Counter, deque
from contextlib import contextmanager
from pathlib import Path

import numpy as np
from map_presentation import choose_map, occupancy_colors, scan_freshness
from render_policy import path_visual_key, model_visual_key
from robot_projection import RobotProjection
from robot_coordinator import RobotCoordinator
from gui_client_lifecycle import ClientUI, ViewCache

APP_DIR = Path(__file__).resolve().parent
REPO_ROOT = APP_DIR.parents[1]
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))
from motion_feedback import MotionFeedback
from teach_routes import RouteStore, map_identity, validate_recorded_stops, SHARED_SESSION as TEACH_SESSION
from navigation_ui import inspect_bag, route_summary, slam_selection, workflow_help
from coverage_analysis import detect_mapping_blind_holes, detect_localization_missed
from navigation_session import SESSION as TASK_STATE
from ground_model import GroundPlane
sys.path.insert(0, str(REPO_ROOT / "src" / "n01_live_navigation"))
from n01_live_navigation.task_status import NavigationTaskView, planning_wait_description
from n01_live_navigation.degraded_motion import reviewed_path_continuity
from n01_live_navigation.calibration_store import load_map_ground, save_map_ground
from n01_live_navigation.localization_health import compute_localization_health
sys.path.insert(0, str(REPO_ROOT / "src" / "n01_static_map"))
from n01_static_map.pcd_xyz import parse_pcd_xyz

TEACH_STORE = RouteStore(REPO_ROOT.parent/'n01_runtime/routes')

# ---------------------------------------------------------------------------
# ROS transport
# ---------------------------------------------------------------------------
from ros_bridge import RosBridgeRuntime, RosWorker, _ENV_OK, configure_ros_bridge
from sensor_msgs.msg import PointCloud2

from slam_backend_profiles import (
    FAST_LIO_PROFILE, BackendProfile, diagnostic_topic_pairs,
    format_metric, profile_for, required_census_topics, resolve_runtime_backend,
)
from gui_config import (
    ACCENT,
    APP_DIR,
    BACKEND_FAST_LIO,
    BACKEND_OPTIONS,
    BACKEND_VENDOR,
    CENSUS_TOPICS,
    COL_ERR,
    COL_IDLE,
    COL_MAP,
    COL_OK,
    COL_RELOC,
    COL_TRACK,
    COL_WARN,
    DEFAULT_FAST_LIO_MAP,
    DEFAULT_MAP_PATH,
    DESK_CHAIN_NODES,
    FAST_LIO_NODES,
    FITNESS_THRESHOLD,
    GLOBAL_PATH_TOPIC,
    GOAL_TOPIC,
    GRID,
    GRID_IMAGE_PX,
    GRID_MAX_N,
    GROUND_CLEARANCE_M,
    GUARD_SCRIPT,
    GUI_CONFIG_DIR,
    INITIAL_POSE_TOPIC,
    LOCALIZATION_PARAMS,
    LOCAL_PATH_TOPIC,
    LOC_NODE,
    LOC_SRV_DESC,
    MAPPING_BAG_DIR,
    MAPPING_PARAMS,
    MAP_NODE,
    MAP_SRV_DESC,
    MAX_PTS_VIEW,
    MUTED,
    NAV_ENTRY,
    NAV_REPO,
    NAV_RVIZ_CONFIG,
    NODE_EXEC_HINTS,
    OCCUPANCY_GRID_DIR,
    REPO_ROOT,
    ROSK,
    RUNTIME_DIR,
    SERVICES_DEF,
    SEVERITY,
    SLAM_MAPS_DIR,
    STATIC_TF_PARAMS,
    SURFACE,
    TEXT,
    TOPICS_DEF,
    TRAIL_C,
    TRAIL_MAX,
    UNMANAGED_HINTS,
    _GRID_MIN_INTERVAL_S,
    _PROC_DENY,
    detect_rosk as _detect_rosk,
    has_rosk_prefix,
)
from gui_process_census import (
    _abs_name,
    _fmt_proc,
    _is_protected,
    _node_hints,
    _pid_alive,
    _proc_start_ticks,
    _ps_snapshot,
    RuntimePerfLogger,
    _safe_signal_record,
    collect_unmanaged_residue,
    compute_node_kill_plan,
    host_procs,
    pc2_to_xyz as _pc2_to_xyz_impl,
    run_node_kill,
)
import mission_backend
from mission_backend import (
    MissionBackendRuntime, configure_mission_backend, _AUTO_RELOC_STATE,
    _run_geometry_calibration_job,
    _rpy_matrix,
    _load_lidar_to_base_extrinsic,
    transform_lidar_points_to_base,
    RoutePaused,
    _start_owned_motion,
    _stop_owned_motion,
    RouteLocalizationWait,
    _await_route_stable,
    _hold_route_for_localization,
    _check_route_binding,
    _check_route_goal_gate,
    _wait_route_motion,
    _start_route_motion_when_ready,
    _route_uses_prediction,
    _route_live,
    _execute_recorded_route,
    _run_route_mission,
    _fast_lio_status_text,
    _wait_for_fast_lio_valid,
    _capture_body_scan_2d,
    _ensure_relocalization_session,
    _finalize_saved_map_pcd,
    _finalize_vendor_map,
    _fit_nav_ground,
    _fit_navigation_plane,
)
from process_supervisor import (
    GlobalLifecycleManager, ProcManager, SupervisorRuntime, configure_runtime,
    fallback_stop_all, run_navigation_lifecycle,
)
from gui_state import AppState, _DESK_LOG_NOISE, _keep_desk_line, walk
from scene3d import Scene3DController
from gui_styles import CONSOLE_HEAD
from gui_data_chain import CHAIN_COLUMNS, CHAIN_CSS, DataChain, node_present
from gui_log_filter import GuiLogDeduplicator, normalize_gui_log_line
import map_pipeline
from map_pipeline import (
    _points_to_grid_layer, _rasterize, _grid_overlay, _render_grid_frame,
    _finish_frame, _project_occupancy, _goal_footprint_status,
    _envelope_conflict_cells, _render_occupancy_frame, _mapping_3d_revision,
)
from gui_map_render import (
    _BLANK_PNG,
    _GRID_BASE_PTS,
    _GRID_LIVE,
    _GRID_REF,
    _OCC_BASE_CACHE,
    DisplaySnapshotKey,
    PROCESS_RENDER_CACHE,
    _map_xy_to_pixel,
    _placeholder_png,
    load_occupancy_base_for_pcd,
    save_posterior_map,
    summarize_posterior_changes,
)
from auto_relocalization import (
    LastPoseStore,
    loc_converged,
)

SCENE3D_CACHE_DIR = Path("/tmp/n01_gui_3d_assets")
_ROBOT_DESCRIPTION_CACHE_NAME = "last_robot_description.urdf"

def _has_rosk_prefix() -> bool:
    """True when AMENT_PREFIX_PATH contains packages from the selected release."""
    return has_rosk_prefix(ROSK)

# Public UI/topic constants (mirrored from gui_config for contract tests)
GOAL_TOPIC = "/move_base_simple/goal"
GLOBAL_PATH_TOPIC = "/planning/global_path"
LOCAL_PATH_TOPIC = "/n01/navigation/path"
STATIC_TF_PARAMS = os.path.join(NAV_REPO, "config", "n01_static_tf_params.yaml")

# Mapping and its replay bag are one lifecycle: one start, one close.
_DEFAULT_BAG_TOPICS = (
    "/livox/lidar", "/livox/imu", "/livox/lidar/geo_filtered",
    "/imu/data", "/imu/rpy/filtered", "/odom",
    "/tf", "/tf_static", "/robot_pose",
    "/mapping_status", "/cloud_map",
    "/n01/fast_lio/odometry", "/n01/fast_lio/path",
    "/n01/fast_lio/map_alignment",
    "/n01/fast_lio/relocalization_status",
    "/n01/vendor_mapping/pose_raw", "/n01/localization/pose",
    "/n01/ground_reference/pose", "/n01/ground_reference/status", "/joint_states",
)
MAPPING_BAG_TOPICS = tuple(
    item.strip() for item in os.environ.get(
        "N01_MAPPING_BAG_TOPICS", ",".join(_DEFAULT_BAG_TOPICS)).split(",")
    if item.strip()) or _DEFAULT_BAG_TOPICS
_GRID_DIAG = {}

def node_kill_plan(node_name: str, snap: list[dict] | None = None) -> dict:
    return compute_node_kill_plan(node_name, snap=snap, manager=globals().get("PROCS"))

def execute_node_kill(node_name: str, include_external: bool = False) -> None:
    run_node_kill(node_name, node_kill_plan(node_name),
                  include_external=include_external, log_fn=push_log)

def pc2_to_xyz(msg: PointCloud2) -> np.ndarray | None:
    return _pc2_to_xyz_impl(msg, log_fn=push_log)

# Share the complete process state as well as the worker.  A few embedding
# launchers can load this file under more than one module name (for example
# ``__main__`` and ``slam_lite_gui``).  Reusing only the worker in that case
# leaves the UI reading a newly-created AppState while the worker updates the
# first module's AppState, which looks exactly like "ROS connected but GUI is
# waiting forever".  The builtins registry is process-local and PID-scoped.
_state_registry = getattr(builtins, "_N01_SLAM_GUI_PROCESS_STATE_REGISTRY", None)
if not isinstance(_state_registry, dict) or _state_registry.get("pid") != os.getpid():
    _state_registry = {"pid": os.getpid(), "state": AppState()}
    setattr(builtins, "_N01_SLAM_GUI_PROCESS_STATE_REGISTRY", _state_registry)
STATE = _state_registry["state"]

def _select_scan_synchronized_pose(
    pose, control_pose, scan_body_pose, scan_stamp_ns: int,
    scan_body_stamp_ns: int, live_scan_active: bool, tolerance_s: float = 0.25,
):
    """Return the pose matching the displayed scan and its timestamp skew."""
    base = control_pose if control_pose is not None else pose
    if not live_scan_active or scan_body_pose is None:
        return base, None
    if scan_stamp_ns <= 0 or scan_body_stamp_ns <= 0:
        return base, None
    skew_ms = abs(int(scan_body_stamp_ns) - int(scan_stamp_ns)) / 1_000_000.0
    if skew_ms <= float(tolerance_s) * 1000.0:
        return scan_body_pose, skew_ms
    return base, skew_ms

def format_live_status_summary(*, frame: str, localization_state: str,
                               localization_quality_pct=None,
                               localization_error_m=None,
                               localization_health=None,
                               localization_health_reason=None,
                               scene_status=None,
                               scan_pose_skew_ms=None, scan_active: bool = False,
                               navigation_state: str = "not_started") -> str:
    """Pure formatter for the compact map-side ROS ground-truth strip."""
    clean_frame = str(frame or "").lstrip("/")
    frame_text = "坐标系: map ✓" if clean_frame == "map" else (
        f"坐标系: {clean_frame} ⚠" if clean_frame else "坐标系: 未知 ⚠")
    state = str(localization_state or "not_started").lower()
    health = str(localization_health or "").upper()
    scene = scene_status if isinstance(scene_status, dict) else {}
    if health == "DRIFT":
        detail = []
        try:
            detail.append(f"重合率 {float(scene['prior_inlier_ratio']) * 100:.0f}%")
        except (KeyError, TypeError, ValueError):
            pass
        correction = scene.get("align_correction_xyyaw")
        if (scene.get("align_suggestion_ready") is True
                and isinstance(correction, (list, tuple)) and len(correction) >= 3):
            try:
                shift = math.hypot(float(correction[0]), float(correction[1]))
                yaw = abs(math.degrees(float(correction[2])))
                detail.append(f"建议修正 {shift:.2f}m/{yaw:.0f}°")
            except (TypeError, ValueError):
                pass
        detail.append("建议重定位")
        loc_text = "定位: 漂移" + f" ({' · '.join(detail)})"
    elif health == "UNKNOWN":
        loc_text = f"定位: 状态未知 ({localization_health_reason or '底图状态未知'})"
    elif health == "DEGRADED":
        loc_text = f"定位: 降级 ({localization_health_reason or '状态异常'})"
    elif state == "locked":
        detail = []
        if localization_quality_pct is not None:
            detail.append(f"{float(localization_quality_pct):.0f}%")
        if localization_error_m is not None:
            detail.append(f"{float(localization_error_m) * 100:.1f}cm")
        loc_text = "定位: 已锁定" + (f" ({' · '.join(detail)})" if detail else "")
    elif state in ("relocalizing", "relocalization"):
        loc_text = "定位: 重定位中"
    else:
        loc_text = "定位: 未启动"
    if not scan_active:
        scan_text = "扫描同步: 未启动"
    elif scan_pose_skew_ms is None:
        scan_text = "扫描同步: 等待位姿"
    elif float(scan_pose_skew_ms) <= 250.0:
        scan_text = "扫描同步: 正常"
    else:
        scan_text = f"扫描同步: 延迟 {float(scan_pose_skew_ms):.0f}ms"
    nav = str(navigation_state or "not_started").lower()
    nav_text = {"ready": "导航: 就绪", "blocked": "导航: 阻塞"}.get(nav, "导航: 未启动")
    return " · ".join((frame_text, loc_text, scan_text, nav_text))

def format_2d_scale_info(canvas_px: int, extent_m: float, *,
                         grid_width: int | None = None,
                         grid_height: int | None = None,
                         grid_resolution_m: float | None = None) -> str:
    """Format the exact canvas/view scale and optional source-grid geometry."""
    pixels = max(1, int(canvas_px))
    extent = max(0.0, float(extent_m))
    text = (f"画布 {pixels}×{pixels} px · 视野 {extent:.1f}×{extent:.1f} m · "
            f"{extent / pixels * 100.0:.1f} cm/px")
    if (grid_width is not None and grid_height is not None
            and grid_resolution_m is not None):
        text += (f" · 底图 {int(grid_width)}×{int(grid_height)} 格 · "
                 f"{float(grid_resolution_m) * 100.0:.1f} cm/格")
    return text

_GUI_LOG_DEDUP = GuiLogDeduplicator()

def _queue_log_line(sev: str, text: str) -> None:
    STATE.log_q.put(f"[{time.strftime('%H:%M:%S')}] {SEVERITY.get(sev, sev)} {text}")

def push_log(sev: str, text: str) -> None:
    for output_sev, output_text in _GUI_LOG_DEDUP.process(sev, text):
        _queue_log_line(output_sev, output_text)

def publish_motion_events(events) -> None:
    for event in events:
        push_log(event['level'], event['text'])
        STATE.motion_events.put(event)
        # Preserve execution results across browser reconnects and GUI restarts.
        try:
            folder = RUNTIME_DIR / 'logs'
            folder.mkdir(parents=True, exist_ok=True)
            with (folder / 'gui_motion_events.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(dict(timestamp=time.strftime('%Y-%m-%d %H:%M:%S'),
                                             **event), ensure_ascii=False) + '\n')
        except OSError as exc:
            push_log('warn', f'运动事件日志写入失败：{exc}')

def effective_session_mode() -> str:
    age_of = getattr(STATE, "age_of", None)

    def fresh(key):
        age = age_of(key)
        return age is not None and age < 4.0

    mapping = getattr(STATE, "mapping", {}).get("session") == "mapping"
    locating = getattr(STATE, "loc", {}).get("session") in ("tracking", "relocalization")
    if callable(age_of):
        if mapping and fresh("mapping_status"):
            return "mapping"
        if locating and (fresh("loc_status") or fresh("fast_lio_relocalization")):
            return "localization"
    running_fn = getattr(PROCS, "running", None)
    desk_running = bool(running_fn("desk")) if callable(running_fn) else True
    desk = getattr(PROCS, "desk_mode", "") if desk_running else ""
    if desk in ("mapping", "fast_lio_mapping"):
        return "mapping"
    if desk in ("loc", "fast_lio_loc"):
        return "localization"
    if not callable(age_of):
        if mapping:
            return "mapping"
        if locating:
            return "localization"
    return ""

# ---------------------------------------------------------------------------
# ROS 工作线程
# ---------------------------------------------------------------------------
# Keep one worker object per interpreter even if this module is imported/reloaded
# through an embedding server. A new OS process gets a new registry automatically.
_registry = getattr(builtins, "_N01_SLAM_GUI_ROS_WORKER_REGISTRY", None)
if not isinstance(_registry, dict) or _registry.get("pid") != os.getpid():
    _registry = {"pid": os.getpid(), "worker": RosWorker()}
    setattr(builtins, "_N01_SLAM_GUI_ROS_WORKER_REGISTRY", _registry)
WORKER = _registry["worker"]

_coordinators = getattr(builtins, "_N01_GUI_COORDINATOR_REGISTRY", None)
if not isinstance(_coordinators, dict) or _coordinators.get("pid") != os.getpid():
    _coordinators = {"pid": os.getpid(), "coordinator": RobotCoordinator()}
    builtins._N01_GUI_COORDINATOR_REGISTRY = _coordinators
COORDINATOR = _coordinators["coordinator"]

# ---------------------------------------------------------------------------
# 可选节点管理（默认关闭）
# ---------------------------------------------------------------------------
configure_runtime(SupervisorRuntime(
    get_state=lambda: STATE,
    push_log=lambda level, message: push_log(level, message),
    start_ticks=lambda pid: _proc_start_ticks(pid),
    keep_line=lambda line: _keep_desk_line(line),
    publish_motion_events=lambda events: publish_motion_events(events),
    clear_fast_status_locked=lambda: _clear_fast_status_locked(),
    run_navigation=lambda *args, **kwargs: run_navigation_lifecycle(*args, **kwargs),
))

_process_manager_registry = getattr(builtins, '_N01_GUI_PROCESS_MANAGER_REGISTRY', None)
if not isinstance(_process_manager_registry, dict) or _process_manager_registry.get('pid') != os.getpid():
    # NiceGUI may execute the page module again for another browser client.
    # Keep lifecycle ownership attached to the GUI process, not one page import.
    previous = WORKER._run.__func__.__globals__.get('PROCS')
    _process_manager_registry = {'pid': os.getpid(), 'manager': previous if previous is not None else ProcManager()}
    setattr(builtins, '_N01_GUI_PROCESS_MANAGER_REGISTRY', _process_manager_registry)
PROCS = _process_manager_registry['manager']
for _name, _default in (
        ("runtime_logs_dir", RUNTIME_DIR / "logs"),
        ("active_desk_log_path", None), ("last_desk_log_path", None)):
    if not hasattr(PROCS, _name):
        setattr(PROCS, _name, _default)
_perf_registry = getattr(builtins, "_N01_GUI_PERF_LOGGER_REGISTRY", None)
if not isinstance(_perf_registry, dict) or _perf_registry.get("pid") != os.getpid():
    _perf_registry = {"pid": os.getpid(),
                      "logger": RuntimePerfLogger(RUNTIME_DIR / "logs")}
    setattr(builtins, "_N01_GUI_PERF_LOGGER_REGISTRY", _perf_registry)
PERF_LOGGER = _perf_registry["logger"]

_diagnostic_views = _registry.setdefault("diagnostic_views", set())
configure_ros_bridge(RosBridgeRuntime(
    get_state=lambda: STATE,
    get_procs=lambda: PROCS,
    get_task_state=lambda: TASK_STATE,
    push_log=lambda level, message: push_log(level, message),
    publish_motion_events=lambda events: publish_motion_events(events),
    effective_session_mode=lambda: effective_session_mode(),
    diagnostics_tab_active=lambda: bool(_diagnostic_views),
    perf_logger=lambda: PERF_LOGGER,
    pc2_to_xyz=lambda msg: pc2_to_xyz(msg),
    node_kill_plan=lambda base, snap: node_kill_plan(base, snap),
    description_cache=lambda: Path(SCENE3D_CACHE_DIR) / _ROBOT_DESCRIPTION_CACHE_NAME,
    node_prefix="n01_slam_lite_gui",
))

# ---------------------------------------------------------------------------
# N-01 导航生命周期：路径常量统一来自 gui_config（Single Source of Truth）
# ---------------------------------------------------------------------------
try:
    _saved_ground = load_map_ground(DEFAULT_MAP_PATH)
except (OSError, ValueError, KeyError, TypeError):
    _saved_ground = None
DEFAULT_NAV_GROUND = (float(_saved_ground['a']*_saved_ground['reference_xy'][0]
                            +_saved_ground['b']*_saved_ground['reference_xy'][1]+_saved_ground['c'])
                      if _saved_ground else 0.0)

_lifecycle_registry = getattr(builtins, '_N01_GUI_LIFECYCLE_REGISTRY', None)
if not isinstance(_lifecycle_registry, dict) or _lifecycle_registry.get('pid') != os.getpid():
    _lifecycle_registry = {'pid': os.getpid(), 'manager': GlobalLifecycleManager(PROCS)}
    setattr(builtins, '_N01_GUI_LIFECYCLE_REGISTRY', _lifecycle_registry)
LIFECYCLE = _lifecycle_registry['manager']

# 兜底：即使 nicegui 的 on_shutdown 没跑到（解释器正常收尾），
# 也在这里把 GUI 拉起的 desk / RViz / Foxglove 整组停掉。
# 例外：退出时 deactivate_mapping 保存 PCD 失败/超时，服务端可能仍在写盘；
# 此时 desk 与 bag 必须保留（否则整张地图连同录包一起丢），由 _shutdown_app
# 置位 _PRESERVE_SHUTDOWN_SAVE_FAIL 来禁止本次兜底清理。
_PRESERVE_SHUTDOWN_SAVE_FAIL = False

def _fallback_stop_all() -> None:
    fallback_stop_all(PROCS, _PRESERVE_SHUTDOWN_SAVE_FAIL)

atexit.register(_fallback_stop_all)

# ---------------------------------------------------------------------------
# 图表数据
# ---------------------------------------------------------------------------
UI = ClientUI(lambda: ui.context.client)
_chart_cache = ViewCache(UI,'chart',{"key": None, "pts": [], "option": None})

def _current_body_yaw():
    with STATE.lock:
        pose = STATE.control_pose or STATE.pose
    return float(pose[2]) if pose is not None else None

def _freeze_goal_yaw() -> None:
    yaw = _current_body_yaw()
    if yaw is not None:
        with STATE.lock:
            STATE.goal_yaw_frozen = yaw

def _goal_yaw_mode(on: bool) -> None:
    if UI.get("goal_yaw"):
        UI["goal_yaw"].enabled = bool(on)
    if not on:
        _freeze_goal_yaw()
    try:
        draw_grid(force=True)
    except Exception:  # noqa: BLE001
        pass

def _set_view_range(value: float) -> None:
    """Preset buttons write the single manual range value."""
    if UI.get("range"):
        UI["range"].value = float(value)
    try:
        draw_grid(force=True)
    except Exception:  # noqa: BLE001
        pass

# ---------------------------------------------------------------------------
# UI 基础组件
# ---------------------------------------------------------------------------
from nicegui import app, ui  # noqa: E402

# Widget access resolves the current page; never share Element instances.

def _lbl(text: str, cls: str = "text-xs text-slate-300"):
    return ui.label(text).classes(cls)

def _kv(key: str, initial: str = "—"):
    """单格原子指标卡（键在上、值在下），避免多列 grid 键值错位与纵向堆叠膨胀。"""
    with ui.column().classes("kv-cell gap-0.5 min-w-0"):
        _lbl(key, "text-[11px] font-medium text-slate-400 leading-tight truncate w-full")
        val = ui.label(initial).classes("font-semibold text-xs text-slate-100 leading-snug break-words w-full")
    return val

def _set(el, text: str, color: str | None = None) -> None:
    """只有文本/颜色实际变化时才写 DOM。"""
    c = color or TEXT
    state = (text, c)
    if getattr(el, "_n01_set_state", None) == state:
        return
    el._n01_set_state = state
    el.set_text(text)
    el.style(replace=f"color:{c}")

def update_cached_status(el, text: str, class_name: str) -> bool:
    """Update a status element only when its rendered payload changed."""
    state = (text, class_name)
    if getattr(el, "_n01_status_state", None) == state:
        return False
    el._n01_status_state = state
    el.set_text(text)
    el.classes(replace=class_name)
    return True

_UI_SYNC_KEYS: set[str] = set()

@contextmanager
def ui_sync_guard(key: str):
    """Prevent programmatic widget synchronization from re-entering callbacks."""
    if key in _UI_SYNC_KEYS:
        yield False
        return
    _UI_SYNC_KEYS.add(key)
    try:
        yield True
    finally:
        _UI_SYNC_KEYS.discard(key)

def ui_callback_allowed(key: str) -> bool:
    return key not in _UI_SYNC_KEYS

def _session_cn(s: str) -> str:
    return {"idle": "空闲", "relocalization": "重定位", "tracking": "追踪",
            "mapping": "建图中"}.get((s or "").lower(), s or "—")

def _session_color(s: str) -> str:
    return {"idle": COL_IDLE, "relocalization": COL_RELOC, "tracking": COL_TRACK,
            "mapping": COL_TRACK}.get((s or "").lower(), TEXT)

def _card(title: str):
    card = ui.card().classes("w-full q-pa-sm gap-2 compact-card")
    with card:
        _lbl(title, "text-sm font-semibold text-slate-100")
    return card

def _selected_localization_map() -> str:
    try:
        return os.path.abspath(os.path.expanduser(str(UI["map_path"].value or "").strip()))
    except (AttributeError, KeyError, TypeError, asyncio.CancelledError):
        return ""

def _validate_selected_localization_map(*, notify: bool = True) -> str:
    path = _selected_localization_map()
    if path and os.path.isfile(path):
        return path
    message = ("请先在统一地图选择器中选择有效的 PCD 地图；定位尚未启动。"
               if not path else f"定位地图不存在或不是文件：{path}；定位尚未启动。")
    push_log("warn", message)
    if notify:
        notify_user(message, type="warning")
    return ""

def build_slam_profile(fast: bool, task: str, *, record_bag: bool | None = None) -> dict:
    """Build a backend profile, optionally applying the GUI's mapping choice."""
    profile = dict(slam_selection(fast, task))
    if task == "建图" and record_bag is not None:
        profile["record_bag"] = bool(record_bag)
    return profile

async def lifecycle_start_slam(mode: str) -> bool:
    if mode not in ('mapping', 'loc'):
        raise ValueError(f'未知建图定位模式：{mode}')
    # Keep the isolated AST contract tests dependency-light while enforcing the
    # real GUI contract before any process/state mutation.
    validator = globals().get('_validate_selected_localization_map')
    selected_map = validator() if mode == 'loc' and validator is not None else (
        str(UI['map_path'].value or '').strip() if mode == 'loc' else '')
    if mode == 'loc' and validator is not None and not selected_map:
        return False
    if PROCS.running('desk'):
        notify_user('已有建图定位会话运行，请先停止再切换组合', type='warning')
        return False
    _lc = globals().get('LIFECYCLE')
    existing_navigation = _lc._active_navigation_identity() if _lc is not None else None
    if existing_navigation is not None:
        existing_note = (f'已有导航实例 PID={existing_navigation[0]}；本次仅启动SLAM，不会启动导航。'
                         '若它属于上次SLAM会话，请从原入口停止后重新启动导航，不能混用新旧坐标会话。')
        push_log('warn', existing_note)
        notify_user(existing_note, type='warning')
    backend = UI['slam_backend'].value if UI.get('slam_backend') else BACKEND_VENDOR
    fast = backend == BACKEND_FAST_LIO
    task = '定位' if mode == 'loc' else '建图'
    record_widget = UI.get('map_record_bag') if mode == 'mapping' else None
    record_bag = bool(record_widget.value) if record_widget is not None else None
    profile_builder = globals().get('build_slam_profile')
    profile = (profile_builder(fast, task, record_bag=record_bag)
               if profile_builder is not None else slam_selection(fast, task))
    UI['mg_enable'].value = True
    UI['mg_mode'].value = '定位 desk' if profile['engine_mode'] == 'loc' else '建图 desk'
    previous = getattr(PROCS, 'slam_selection', {})
    PROCS.slam_selection = profile
    with STATE.lock:
        STATE.mapping['session'] = '—'
        getattr(STATE, 'mapping_floor_cells', set()).clear()
        STATE.search_grid = None
        STATE.loc.update(session='—', map_loaded=None, reloc_ok=None, reloc_fitness=None)
        _clear_fast_status_locked()
        for key in ('n01_status','loc_status','mapping_status','pose','body_pose','cloud_map'):
            STATE.recv_t[key] = 0.0
    push_log('info', f"启动选择：{backend} / {task}；底层模式={profile['engine_mode']}")
    try:
        if fast:
            saved = selected_map
            output = str(UI['fast_lio_map'].value or DEFAULT_FAST_LIO_MAP).strip()
            if not output.lower().endswith('.pcd'):
                output = DEFAULT_FAST_LIO_MAP
            # start_fast_lio only validates and spawns the guarded launcher; it
            # does not wait for localization convergence.  Calling it directly
            # also keeps this lifecycle entry deterministic in headless tests.
            ok = ProcManager.start_fast_lio(
                PROCS, profile['engine_mode'], saved, output,
                record_bag=profile['record_bag'])
            if ok:
                with STATE.lock:
                    STATE.loc['map_path'] = saved if profile['needs_pcd'] else ''
            notify_user('FAST-LIO2 已启动' if ok else 'FAST-LIO2 启动失败，见日志',
                      type='positive' if ok else 'negative')
        else:
            desk_result = await start_desk()
            if desk_result is None:
                # Cancelling the confirmation is not a failed startup.
                PROCS.slam_selection = previous
                return False
            desk_ok = bool(desk_result)
            if not desk_ok:
                notify_user(f"{task} 启动失败，请查看日志", type="negative")
                PROCS.slam_selection = previous
                return False
            map_ok = True
            if mode == 'loc':
                reload_action = globals().get('apply_map_path')
                if reload_action is not None:
                    map_ok = bool(await reload_action(activate=True, notify_result=False))
                if map_ok:
                    notify_user("定位已启动并加载地图", type="positive")
                elif PROCS.running('desk'):
                    push_log('warn', '定位进程已启动，但自动加载地图超时/失败；保留当前定位后端选择')
                    notify_user('定位进程已启动，但自动加载地图超时/失败，请点击切换/重载地图',
                                type='warning')
                    return False
                else:
                    notify_user("定位 启动失败，请查看日志", type="negative")
                    PROCS.slam_selection = previous
                    return False
            else:
                notify_user(f"{task} 启动成功", type="positive")
            ok = desk_ok and map_ok
        if not ok:
            PROCS.slam_selection = previous
        return bool(ok)
    except Exception:
        PROCS.slam_selection = previous
        raise

async def _start_with_fresh_census(operation, argument):
    # Idle census ticks can exceed the launch checks' 15-second freshness limit.
    with STATE.lock:
        stamp = STATE.census_at
    if not stamp or time.monotonic() - stamp >= 14.0:
        WORKER.force_census()
        for _ in range(40):
            await asyncio.sleep(0.05)
            with STATE.lock:
                if STATE.census_at != stamp:
                    break
    # The launch checks still reject stale data if the worker timed out.
    return await operation(argument)

async def guarded_lifecycle_start_slam(mode: str):
    return await run_with_busy_guard("slam", _start_with_fresh_census, lifecycle_start_slam, mode)

async def start_selected_rviz() -> None:
    """Open exactly one RViz profile for the active task context."""
    active_tab = getattr(UI.get("task_tabs"), "value", None)
    if active_tab == "导航":
        await start_nav_visualization()
        return
    mapping = (active_tab == "建图" or
               (PROCS.running('desk') and PROCS.desk_mode in ('mapping', 'fast_lio_mapping')))
    await start_slam_rviz('mapping' if mapping else 'loc')

def notify_user(message, **kwargs):
    """All result toasts disappear after five seconds; confirmation dialogs are separate."""
    if not UI.available:return None
    kwargs['timeout']=5000
    kwargs['close_button']=False
    return ui.notify(message, **kwargs)

def _slow_notice(msg: str, sev: str = "warn", terminal: bool = False) -> None:
    """慢速行驶结果写进 STATE，由 refresh_panels 统一显示（单一写者，避免 0.5 s 被覆盖）。"""
    with STATE.lock:
        STATE.slow_status = msg
        if terminal or sev == 'err':
            STATE.motion_result = msg
    terminal = terminal or sev == 'err'
    publish_motion_events([dict(text=msg, level=sev, notify=terminal, terminal=terminal)])

def _teach_view(message=''):
    if not UI.available:return
    route = TEACH_SESSION.loaded
    points = TEACH_SESSION.points if TEACH_SESSION.active else (route['points'] if route else [])
    if UI.get('teach_table'):
        UI['teach_table'].rows = [dict(index=i+1, name=p['name'], x=round(p['x'],3),
             y=round(p['y'],3), yaw=round(math.degrees(p['yaw']),1), wait=p['wait_s'])
             for i,p in enumerate(points)]
        UI['teach_table'].update()
    if UI.get('teach_result'):
        state = ('地图巡航草稿' if TEACH_SESSION.source == 'map' else '手动路线草稿') if TEACH_SESSION.active else '路线预览'
        UI['teach_result'].set_text(message or f"{state} · {len(points)} 个站点")
    if UI.get('teach_execution'):
        UI['teach_execution'].set_text(route_summary(route) if route and not TEACH_SESSION.active
                                       else '运行时先到第一个站点，再按编号依次到达。')
    if UI.get('teach_station_states'):
        UI['teach_station_states'].set_text(json.dumps(points,ensure_ascii=False,indent=2))
    _update_route_overlay()

def _teach_map_path():
    with STATE.lock:
        loc=dict(STATE.loc)
    selected=str(UI['map_path'].value or '') if UI.get('map_path') else ''
    path=str(loc.get('map_path','')) if loc.get('map_loaded') is True else selected
    if not path or not os.path.isfile(path):
        raise ValueError('请先选择有效 PCD 地图，再加载或新建路线')
    return path

def _teach_context():
    if PROCS.running('execution'):
        raise ValueError('请先停止自动执行器，再进行路线记录或更换路线')
    with STATE.lock:
        loc=dict(STATE.loc);pose=STATE.pose;z=STATE.pose_z
        frame=STATE.pose_frame;child=getattr(STATE,'pose_child_frame','')
    if (not STATE.ros_ready or loc.get('session')!='tracking' or loc.get('reloc_ok') is not True
            or loc.get('map_loaded') is not True):
        raise ValueError('需要加载地图并完成定位后才能路线记录')
    if (pose is None or z is None or frame!='map' or child!='base_link'
            or (STATE.age_of('pose') or 999)>.5 or (STATE.age_of('loc_status') or 999)>1.5):
        raise ValueError('定位位姿过期或参考帧不匹配')
    path=str(loc.get('map_path',''))
    if not path or not os.path.isfile(path):
        raise ValueError('当前定位地图路径不可用')
    return path,(pose[0],pose[1],z,pose[2])

def _capture_station_state(after):
    with STATE.lock:
        pose=getattr(STATE,'pose_snapshot',None)
        odom=getattr(STATE,'odom_snapshot',None)
        joints=getattr(STATE,'joint_snapshot',None)
        loc=dict(STATE.loc)
        bridge=dict(getattr(STATE,'readiness',{}) or {})
    if pose is None or odom is None:
        raise ValueError('站点状态采集未就绪，请重启 GUI 后再记录')
    if math.dist(pose['position'],after[:3])>1e-6:
        raise ValueError('记录期间定位更新，请停车后重试')
    if (STATE.age_of('odom') or 999)>.3 or math.sqrt(sum(v*v for v in odom['linear']))>.01 or abs(odom['angular'][2])>.02:
        raise ValueError('底盘尚未确认停车，请停车后记录')
    prediction=bridge.get('pose_prediction')
    if prediction and (prediction.get('fault') or
            pose['stamp_ns']-prediction.get('source_stamp_ns',0)>500_000_000):
        raise ValueError('真实定位仍未跟上停车位置，请等待后再记录')
    return json.loads(json.dumps(dict(captured_unix_ns=time.time_ns(),source='measured_stop',
        backend=UI['slam_backend'].value,pose=pose,odometry=odom,joints=joints,
        joint_receive_age_s=STATE.age_of('joint_states'),localization=loc,
        prediction=prediction,control=dict(TASK_STATE.feedback)),allow_nan=False))

async def teaching_action(action):
    if TASK_STATE.active or TASK_STATE.context is not None:
        notify_user('路线运行或暂停中，请先取消再编辑',type='warning');return
    if TEACH_SESSION.busy:
        return
    TEACH_SESSION.busy=True
    try:
        if action in ('begin', 'discard', 'undo', 'load', 'save') and UI.get('teach_table'):
            UI['teach_table'].selected = []
        if action=='discard':
            TEACH_SESSION.discard();_teach_view('已放弃路线草稿');return
        if action=='undo':
            TEACH_SESSION.undo();_teach_view();return
        if action=='rename':
            selected = UI['teach_table'].selected
            if not selected:
                raise ValueError('请先在表格中选中要命名的站点')
            TEACH_SESSION.rename_point(selected[0]['index']-1, UI['teach_point_name'].value)
            UI['teach_point_name'].value = ''
            _teach_view('站点名称已更新');return
        if action=='record':
            path,before=_teach_context()
        elif action=='save':
            if not TEACH_SESSION.active:raise ValueError('没有正在记录的路线')
            path=_teach_map_path() if TEACH_SESSION.source == 'map' else TEACH_SESSION.identity['path']
        else:
            path=_teach_map_path()
        identity=await asyncio.to_thread(map_identity,path,REPO_ROOT/'config/n01_sensor_geometry.json')
        if action=='begin':
            mode = UI.get('navigation_mode')
            is_map = mode is not None and mode.value == '地图巡航路线'
            TEACH_SESSION.begin(identity, source='map' if is_map else 'measured')
            if is_map:
                toggle_map_interaction('route_point')
            _teach_view('按顺序点击 2D 地图添加站点' if is_map else '遥控到点停车后，点击记录当前位姿')
        elif action=='record':
            with STATE.lock:
                before_rx=STATE.recv_t.get('pose',0.)
            await asyncio.sleep(.35)
            current,after=_teach_context()
            snapshot=_capture_station_state(after)
            with STATE.lock:
                if STATE.recv_t.get('pose',0.)<=before_rx:
                    raise ValueError('等待期间未收到新的定位位姿，请检查连接后重试')
            latest=await asyncio.to_thread(map_identity,current,REPO_ROOT/'config/n01_sensor_geometry.json')
            if latest!=identity:
                raise ValueError('记录期间地图或安装模型发生变化')
            name=str(UI['teach_point_name'].value or '').strip()
            wait=float(UI['teach_wait'].value or 0.)
            TEACH_SESSION.record(latest,before,after,name,wait,state=snapshot)
            push_log('info',f'已记录 {TEACH_SESSION.points[-1]["name"]}：map ({after[0]:.3f}, {after[1]:.3f}) yaw={math.degrees(after[3]):.1f}°')
            UI['teach_point_name'].value=''
            _teach_view()
        elif action=='save':
            if TEACH_SESSION.source == 'measured':
                validate_recorded_stops(TEACH_SESSION.points)
            saved=await asyncio.to_thread(TEACH_SESSION.save,TEACH_STORE,
                str(UI['teach_name'].value or ''),identity,bool(UI['teach_return'].value))
            TEACH_SESSION.loaded=await asyncio.to_thread(TEACH_STORE.load,saved,identity)
            TEACH_SESSION.loaded_path=saved
            UI['teach_saved'].options=TEACH_STORE.list();UI['teach_saved'].value=saved;UI['teach_saved'].update()
            _teach_view(f'路线已保存：{TEACH_SESSION.loaded["name"]} · {len(TEACH_SESSION.loaded["points"])}点')
            push_log('ok',f'路线记录路线已保存：{saved}')
        elif action=='load':
            if TEACH_SESSION.active:
                raise ValueError('请先保存或放弃当前路线记录')
            selected=UI['teach_saved'].value
            if not selected:
                raise ValueError('请先选择已保存路线')
            TEACH_SESSION.loaded=await asyncio.to_thread(TEACH_STORE.load,selected,identity)
            TEACH_SESSION.loaded_path=selected
            _teach_view(f'已加载 {TEACH_SESSION.loaded["name"]}，仅预览，不触发运动')
    except (ValueError,OSError,TypeError,KeyError) as exc:
        _teach_view(f'路线记录操作失败：{exc}');push_log('warn',f'路线记录操作失败：{exc}')
    finally:
        TEACH_SESSION.busy=False

async def manage_saved_route(action):
    if TEACH_SESSION.busy:return
    if action=='delete' and (TASK_STATE.active or TASK_STATE.context is not None):
        notify_user('路线运行或暂停中，请先取消再删除',type='warning');return
    TEACH_SESSION.busy=True
    try:
        selected=UI['teach_saved'].value
        if action=='refresh':
            options=await asyncio.to_thread(TEACH_STORE.list)
            UI['teach_saved'].options=options
            UI['teach_saved'].value=selected if selected in options else None
            UI['teach_saved'].update()
            UI['teach_saved_info'].set_text(f'共 {len(options)} 条已保存路线')
            return
        if not selected:raise ValueError('请先选择已保存路线')
        route=await asyncio.to_thread(TEACH_STORE.load,selected)
        if action=='info':
            UI['teach_saved_info'].set_text(
                f'{route["name"]} · {len(route["points"])}站 · '
                f'地图：{Path(route["map"]["path"]).name} · '
                f'保存：{route.get("created_utc","未知")} · '
                f'结束返回首点：{"是" if route["return_to_start"] else "否"}')
        elif action=='delete':
            if not await _confirm(f'删除路线“{route["name"]}”（{len(route["points"])}站）？删除后将从列表移除，文件保留在路线回收目录。'):
                return
            if TASK_STATE.active or TASK_STATE.context is not None:
                raise ValueError('路线正在运行或暂停，请先取消')
            removed=await asyncio.to_thread(TEACH_STORE.delete,selected)
            if TEACH_SESSION.loaded is not None and TEACH_SESSION.loaded.get('id')==removed.get('id'):
                TEACH_SESSION.loaded=None
                TEACH_SESSION.loaded_path=None
            UI['teach_saved'].options=await asyncio.to_thread(TEACH_STORE.list)
            UI['teach_saved'].value=None;UI['teach_saved'].update()
            UI['teach_saved_info'].set_text(f'已删除：{removed["name"]}')
            _teach_view(f'已删除路线：{removed["name"]}')
            push_log('info',f'已删除路线：{removed["name"]}，文件已移入回收目录')
    except (ValueError,OSError,KeyError,TypeError) as exc:
        push_log('warn',f'路线管理失败：{exc}')
        notify_user(f'路线管理失败：{exc}',type='warning')
    finally:
        TEACH_SESSION.busy=False

async def pause_recorded_route():
    if not TASK_STATE.active:return
    TASK_STATE.pause=True
    await asyncio.to_thread(PROCS.stop,'execution')
    push_log('warn','路线暂停已请求，等待停止确认')

async def run_recorded_route(resume=False):
    temporary = TEACH_SESSION.active and TEACH_SESSION.source == 'map'
    if TASK_STATE.switching or TASK_STATE.active or TEACH_SESSION.busy or (TEACH_SESSION.active and not temporary):
        notify_user('请先结束路线记录或当前任务',type='warning');return
    if temporary and TASK_STATE.mode != '地图巡航路线':
        notify_user('请切回地图巡航路线，或保存/放弃巡航草稿',type='warning');return
    context=TASK_STATE.context
    if resume and context is None:
        notify_user('没有可继续的暂停路线',type='warning');return
    if not resume and context is not None:
        notify_user('已有暂停路线，请继续或取消',type='warning');return
    if not temporary and TEACH_SESSION.loaded is None and context is None:
        notify_user('请先加载已保存路线',type='warning');return
    if PROCS.running('execution'):
        notify_user('请先停止当前单点行驶',type='warning');return
    try:
        speed=float(UI['slow_speed'].value)
        if not math.isfinite(speed) or not .01<=speed<=1.0:raise ValueError()
    except (TypeError,ValueError):
        notify_user('速度上限必须为0.01～1.0 m/s',type='warning');return
    if speed>STATE.nav_speed_mps+1e-6:
        notify_user('请按所选速度重新启动导航后运行路线',type='warning');return
    mode = TASK_STATE.mode
    with STATE.lock:
        goal_generation = STATE.goal_seq
    try:
        if resume:
            route = context['route']
        elif temporary:
            route = TEACH_SESSION.temporary_route(UI['teach_name'].value or '', UI['teach_return'].value)
        else:
            route = TEACH_SESSION.loaded
        route = json.loads(json.dumps(route))
        action = f'从第{context["index"]+1}个站点继续' if resume else '先到第一个站点，再按编号依次移动'
        TEACH_SESSION.busy = True
        if not await _confirm(f'运行路线“{route["name"]}”：{action}。速度上限 {speed:.2f} m/s。确认整段现场可通行且可随时急停？'):
            return
    except ValueError as exc:
        notify_user(str(exc),type='warning')
        return
    finally:
        TEACH_SESSION.busy = False
    with STATE.lock:
        if STATE.goal_seq != goal_generation:
            return
    if (TASK_STATE.active or TASK_STATE.switching or TASK_STATE.mode != mode
            or TASK_STATE.context is not context or PROCS.running('execution')):
        return
    if _MAP_INTERACTION.get('mode') == 'route_point':
        _set_map_interaction(None)
    TASK_STATE.active=True;TASK_STATE.cancel=False;TASK_STATE.pause=False
    if not resume:TASK_STATE.context={'route':route,'index':0,'remaining_wait':None}
    context=TASK_STATE.context
    task=asyncio.create_task(_run_route_mission(route,context,speed))
    TASK_STATE.task=task
    UI.keep_task(task)

def build_teaching_panel():
    with ui.element('div').classes('w-full sub-panel p-2.5 flex flex-col gap-2').bind_visibility_from(
            UI['navigation_mode'], 'value', backward=lambda v: v in ('手动记录路线', '地图巡航路线')):
        with ui.row().classes('w-full items-center justify-between gap-2 flex-wrap'):
            _lbl('站点与路线', 'text-xs font-semibold text-cyan-300')
            ui.label().classes('text-[11px] text-slate-400').bind_text_from(
                UI['navigation_mode'], 'value', backward=lambda v:
                '新建后连续点地图，可直接试跑草稿或保存。虚线表示站点顺序。'
                if v == '地图巡航路线' else '停车记录真实位姿和底盘状态，保存后可按站点顺序回放。')
        with ui.element('div').classes('grid grid-cols-1 xl:grid-cols-2 gap-2.5 items-start w-full'):
            with ui.column().classes('w-full gap-2'):
                with ui.row().classes('gap-2 items-center flex-wrap w-full'):
                    UI['teach_name'] = ui.input('路线名称', placeholder='留空自动命名').props('dense outlined').classes('w-36')
                    UI['teach_point_name'] = ui.input('站点名称', placeholder='留空按编号').props('dense outlined').classes('w-32')
                    UI['teach_yaw'] = ui.number('地图站点朝向 [°]', placeholder='默认当前朝向', min=-180, max=180) \
                        .props('dense outlined').classes('w-36').bind_visibility_from(
                            UI['navigation_mode'], 'value', backward=lambda v: v == '地图巡航路线')
                    UI['teach_wait'] = ui.number('停留[s]', value=1, min=0, max=600).props('dense outlined').classes('w-24')
                    UI['teach_return'] = ui.checkbox('末站回首点', value=False).classes('text-xs')
                with ui.row().classes('gap-1.5 flex-wrap'):
                    for label, action in [('新建', 'begin'), ('重命名选中站点', 'rename'), ('撤销末点', 'undo'),
                                          ('保存路线', 'save'), ('放弃', 'discard')]:
                        ui.button(label, on_click=lambda a=action: teaching_action(a)).props('outline dense size=sm')
                    ui.button('记录当前位姿', on_click=lambda: teaching_action('record')).props('outline dense size=sm') \
                        .bind_visibility_from(UI['navigation_mode'], 'value', backward=lambda v: v == '手动记录路线')
                    UI['set_route_mode'] = ui.button('地图添加站点', on_click=lambda: toggle_map_interaction('route_point')) \
                        .props('outline dense size=sm').bind_visibility_from(
                            UI['navigation_mode'], 'value', backward=lambda v: v == '地图巡航路线')
                with ui.row().classes('gap-1.5 items-center w-full'):
                    saved_options = TEACH_STORE.list()
                    UI['teach_saved'] = ui.select(
                        saved_options, label='已保存路线',
                        value=(TEACH_SESSION.loaded_path if TEACH_SESSION.loaded_path in saved_options else None),
                        on_change=lambda: manage_saved_route('info')
                    ).props('dense outlined').classes('grow min-w-0')
                    ui.button('加载', on_click=lambda: teaching_action('load')).props('outline dense size=sm')
                    ui.button('刷新', on_click=lambda: manage_saved_route('refresh')).props('flat dense size=sm')
                    ui.button('删除', on_click=lambda: manage_saved_route('delete')).props('outline dense size=sm color=negative')
                with ui.row().classes('gap-1.5 flex-wrap'):
                    ui.button('开始运行路线', on_click=lambda: run_recorded_route(False)).props('color=primary dense')
                    ui.button('暂停', on_click=pause_recorded_route).props('outline dense size=sm')
                    ui.button('继续', on_click=lambda: run_recorded_route(True)).props('outline dense size=sm')
                    ui.button('取消', on_click=stop_navigation_motion).props('outline dense size=sm color=negative')
                UI['teach_saved_info'] = ui.label('选择路线查看站点数与绑定地图').classes('text-[11px] text-slate-400 break-all')
                UI['teach_execution'] = ui.label('').classes('text-[11px] text-cyan-200 break-all')
                UI['teach_result'] = ui.label('尚未开始路线记录').classes('text-[11px] text-slate-300 break-all')
            with ui.column().classes('w-full gap-1.5'):
                UI['teach_table'] = ui.table(
                    columns=[dict(name=k, label=v, field=k) for k, v in
                             [('index', '#'), ('name', '名称'), ('x', 'X/m'), ('y', 'Y/m'), ('yaw', '朝向/°'), ('wait', '停留/s')]],
                    rows=[], row_key='index', pagination=5, selection='single'
                ).props('dense flat bordered').classes('w-full text-xs')
                with ui.expansion('站点采样快照（只读）', icon='data_object').classes('w-full compact-expansion'):
                    UI['teach_station_states'] = ui.label('[]').classes(
                        'text-[11px] font-mono whitespace-pre-wrap max-h-40 overflow-auto w-full')
        _teach_view()

async def start_navigation_motion() -> None:
    if PROCS.running('desk') and PROCS.desk_mode in ('mapping', 'fast_lio_mapping'):
        _slow_notice('当前为离线建图，不能启动导航行驶；请保存地图后定位。', 'err')
        return
    if TASK_STATE.switching:
        _slow_notice('正在结束上一任务，请稍候。');return
    if TASK_STATE.context is not None:
        _slow_notice('存在暂停路线，请点击“停车”，或切换模式取消旧路线。');return
    if TASK_STATE.active:
        notify_user('路线已经运行，请使用停止路线',type='warning');return
    if TEACH_SESSION.active or TEACH_SESSION.busy:
        _slow_notice('请先保存或放弃当前路线记录，再启动自动行驶。')
        return
    if _nav_ready_state() is None:
        _slow_notice('请先启动导航并设置目标。','err');return
    try:
        speed = float(UI["slow_speed"].value if UI.get("slow_speed") else 0.4)
    except (TypeError, ValueError):
        speed = 0.4
    if not math.isfinite(speed) or not .01<=speed<=1.0:
        _slow_notice('速度上限必须为0.01～1.0 m/s','err');return
    with STATE.lock:
        STATE.nav_speed_mps = speed
    if PROCS.running('execution'):
        with STATE.lock:
            terminal = (STATE.motion_feedback.terminal or
                        STATE.motion_feedback.state == 'MANUAL_OVERRIDE')
        if not terminal:
            _slow_notice('执行器已运行，请查看行驶状态和受阻原因。'); return
        await asyncio.to_thread(PROCS.stop, 'execution')
    with STATE.lock:
        STATE.motion_feedback = MotionFeedback()
        STATE.motion_feedback.last_rx = time.monotonic()
        STATE.motion_result = '执行已请求，等待执行器反馈'
    cbf_enabled = True
    try: WORKER.set_navigation_pause(False)
    except RuntimeError: pass
    TASK_STATE.cancel=False;TASK_STATE.pause=False;TASK_STATE.feedback={}
    TASK_STATE.task=asyncio.current_task()
    task_id='point_'+uuid.uuid4().hex
    ok=False
    try:
        target=STATE.goal_target
        if target is None:raise RuntimeError('缺少本次目标坐标，请重新选点')
        token=STATE.goal_seq
        # Every map goal has a target pose: send_goal() freezes the requested
        # yaw (or the current heading when the operator did not override it).
        # Always ask the controller to rotate in place after entering .08 m.
        final_yaw = True
        goal_yaw = getattr(STATE, 'external_goal_yaw', None)
        if goal_yaw is None:
            goal_yaw = getattr(STATE, 'goal_yaw_frozen', None)
        ok=await _start_owned_motion(PROCS.start_navigation_execution,speed,cbf_enabled,task_id,target,True,False,final_yaw,goal_yaw)
        if ok:
            await _start_route_motion_when_ready(task_id,STATE.goal_seq,executor_authority=True)
    except asyncio.CancelledError:
        await _stop_owned_motion()
        raise
    except (RuntimeError,ValueError,OSError) as exc:
        ok=False
        await _stop_owned_motion()
        with STATE.lock:STATE.navigation_task.finish('FAILED',str(exc))
        _slow_notice(f'本次行驶未启动：{exc}','err');return
    finally:
        if TASK_STATE.task is asyncio.current_task():TASK_STATE.task=None
    if not ok:
        with STATE.lock:
            STATE.motion_feedback.terminal = True
            STATE.motion_result = '行驶启动失败，请查看进程日志'
    _slow_notice(f"已请求导航运行，最大 {speed:.3f} m/s，CBF={'开启' if cbf_enabled else '关闭（仅 SCAN）'}，等待执行反馈" if ok else "导航运行启动失败；查看日志",
                 "ok" if ok else "err")

async def apply_navigation_speed() -> None:
    try:
        speed=float(UI['slow_speed'].value if UI.get('slow_speed') else STATE.nav_speed_mps)
    except (TypeError,ValueError):
        _slow_notice('速度上限无效','err');return
    if not math.isfinite(speed) or not .01<=speed<=1.0:
        _slow_notice('速度上限必须为0.01～1.0 m/s','err');return
    try:
        WORKER.set_speed_limit(speed)
    except RuntimeError as exc:
        _slow_notice(str(exc),'err');return
    with STATE.lock:
        STATE.nav_speed_mps=speed
    _slow_notice(f'执行速度上限已更新为 {speed:.3f} m/s；规划器启动上限保持不变','ok')

async def pause_navigation_motion() -> None:
    try: WORKER.set_navigation_pause(True)
    except RuntimeError as exc:
        _slow_notice(str(exc),'err');return
    with STATE.lock:
        STATE.motion_result='已暂停执行；任务保留，点击恢复继续'
    _slow_notice('已暂停执行；未取消本次任务','warn')

async def resume_navigation_motion() -> None:
    try: WORKER.set_navigation_pause(False)
    except RuntimeError as exc:
        _slow_notice(str(exc),'err');return
    with STATE.lock:
        STATE.motion_result='已请求恢复执行'
    _slow_notice('已请求恢复执行','ok')

async def stop_navigation_motion() -> None:
    """Hard stop path: intentionally bypass every lifecycle busy guard."""
    try: WORKER.set_navigation_pause(False)
    except RuntimeError: pass
    TASK_STATE.cancel=True;TASK_STATE.pause=False
    paused=not TASK_STATE.active and TASK_STATE.context is not None
    owner=TASK_STATE.task
    had_owner=owner is not None and owner is not asyncio.current_task() and not owner.done()
    if had_owner:
        owner.cancel()
        # Never wait for arbitrary route cleanup on the emergency path.  The
        # owned execution process is stopped independently below.
    await _stop_owned_motion(emergency=True)
    TASK_STATE.active=False;TASK_STATE.context=None;TASK_STATE.binding=None;TASK_STATE.task=None
    message='已取消暂停路线' if paused else '用户停止行驶，未将此操作计为到达成功'
    with STATE.lock:
        STATE.motion_feedback.terminal = True
        STATE.motion_result = message
        STATE.navigation_task.cancel()
        STATE.goal_seq += 1
        STATE.clear_task_display()
        STATE.pending_goal=None
    if UI.get('goal_result'):UI['goal_result'].set_text('本次规划/行驶已取消，可重新选点')
    _teach_view(message);push_log('warn',message)
    if not had_owner and not paused:
        _slow_notice('本次执行已取消：'+message, 'warn', terminal=True)

async def change_navigation_mode(mode):
    if mode==TASK_STATE.mode:return
    if TASK_STATE.switching:return
    old=TASK_STATE.mode;TASK_STATE.switching=True
    try:
        await stop_navigation_motion()
        TASK_STATE.mode=mode
        _set_map_interaction(None)
        _update_route_overlay()
        push_log('info','已结束旧任务，切换导航模式：'+mode)
    except Exception as exc:
        UI['navigation_mode'].value=old
        push_log('err',f'模式切换未完成：{exc}')
    finally:
        TASK_STATE.switching=False

async def _prompt_save_posterior_map(posterior_grid, source_pcd: str, base_grid, base_boundary, ground_plane, ground_xy, drift_events: int = 0) -> None:
    """After stopping navigation, let the operator choose to save the updated posterior map or skip."""
    if not UI.available or posterior_grid is None:
        return
    stats = summarize_posterior_changes(posterior_grid, base_grid)
    orig_stem = Path(source_pcd).stem if source_pcd else "posterior_map"
    ts = time.strftime("%Y%m%d_%H%M%S")
    default_name = f"{orig_stem}_updated_{ts}"
    with ui.dialog().props("persistent") as dlg, ui.card().classes("w-[28rem] gap-3"):
        ui.label("保存本次导航更新后的后验地图？").classes("text-base font-bold")
        ui.label(
            f"先验底图：{orig_stem}（原底图不会被覆盖）"
        ).classes("text-xs text-slate-400")
        ui.label(
            f"本次会话更新：擦除旧静态格 {stats['erased_cells']} · "
            f"新增/确认障碍格 {stats['added_cells']} · 当前自由格 {stats['free_cells']}"
        ).classes("text-xs text-cyan-300")
        if drift_events > 0:
            ui.label(
                f"⚠ 本次会话检测到 {drift_events} 次定位漂移/旋转偏移，漂移期间已自动冻结地图写入，未写入重影墙。"
            ).classes("text-xs text-amber-300")
        name_input = ui.input("新地图名称", value=default_name).classes("w-full")
        with ui.row().classes("w-full justify-end gap-2 mt-2"):
            ui.button("跳过（保留原底图）", on_click=lambda: dlg.submit(None)).props("outline")
            ui.button("保存为新地图", on_click=lambda: dlg.submit(name_input.value)).props("color=primary")
    dlg.open()
    chosen = await dlg
    if not chosen:
        push_log("info", "已跳过保存后验地图，原始先验底图保持不变")
        return
    try:
        res = await asyncio.to_thread(
            save_posterior_map,
            posterior_grid,
            str(chosen),
            source_pcd=source_pcd or None,
            base_grid=base_grid,
            base_boundary=base_boundary,
            ground_plane=ground_plane,
            grid_out_dir=OCCUPANCY_GRID_DIR,
            maps_out_dir=SLAM_MAPS_DIR,
            pcd_reader=parse_pcd_xyz,
        )
        if res.get("pcd") and ground_plane is not None:
            a, b, c = ground_plane
            await asyncio.to_thread(
                save_map_ground,
                res["pcd"],
                {"a": float(a), "b": float(b), "c": float(c), "support": 0, "residual": 0.0},
                ground_xy or (0.0, 0.0),
            )
        msg = (
            f"已保存新后验地图：{res['stem']} "
            f"(PGM/PNG + {'PCD' if res.get('pcd') else '仅栅格'}，"
            f"擦除 {res['erased_pixels']} px，新增 {res['added_pixels']} px)"
        )
        push_log("ok", msg)
        notify_user(msg, type="positive")
    except Exception as exc:  # noqa: BLE001
        err = f"保存后验地图失败：{exc}"
        push_log("err", err)
        notify_user(err, type="negative")

async def navigation_action(action: str) -> None:
    env_extra = None
    stop_posterior_snapshot = None
    if action == "stop":
        with STATE.lock:
            _pg = getattr(STATE, "global_grid", None)
            _gm = getattr(STATE, "ground_model", None)
            _pose = STATE.pose
            _sc = dict(getattr(STATE, "scene_status", {}) or {})
        if _pg is not None and bool(np.any(_pg[0] >= 0)):
            _src_pcd = _selected_pcd_path()
            _bg, _bb = _load_occupancy_base()
            if _gm is not None:
                _plane, _gxy = _gm
                _gplane = (float(_plane.a), float(_plane.b), float(_plane.c))
            else:
                _gxy = (float(_pose[0]), float(_pose[1])) if _pose is not None else (0.0, 0.0)
                _gplane = (0.0, 0.0, float(_grid_ground()))
            stop_posterior_snapshot = (
                (_pg[0].copy(), float(_pg[1]), float(_pg[2]), float(_pg[3]), float(_pg[4])),
                _src_pcd,
                _bg,
                _bb,
                _gplane,
                _gxy,
                int(_sc.get("posterior_drift_events", 0) or 0),
            )
    if action == "start":
        if PROCS.running('desk') and PROCS.desk_mode in ('mapping', 'fast_lio_mapping'):
            msg = '当前为离线建图：请结束并保存地图后进入定位。'
            UI['nav_result'].set_text(msg); push_log('err', msg); return
        with STATE.lock:
            loc = dict(STATE.loc)
        age = STATE.age_of("pose")
        if str(loc.get("session", "")).lower() != "tracking":
            msg = "拒绝启动导航：当前建图定位后端尚未处于 tracking。"
            UI["nav_result"].set_text(msg); push_log("err", msg); return
        if (loc.get("map_loaded") is not True or loc.get("reloc_ok") is not True):
            msg = "拒绝启动导航：地图未加载或 reloc_ok 未确认。"
            UI["nav_result"].set_text(msg); push_log("err", msg); return
        if age is None or age > float(os.environ.get("N01_NAV_MAX_POSE_AGE", "2.0")):
            msg = f"拒绝启动导航：位姿过期（age={age}，阈值={os.environ.get('N01_NAV_MAX_POSE_AGE', '2.0')}s）。"
            UI["nav_result"].set_text(msg); push_log("err", msg); return
        # /body_pose is published by the scan bridge inside the navigation stack
        # we are about to start. The driving gate still enforces freshness.
        body_age = STATE.age_of("body_pose")
        if body_age is None or body_age > float(os.environ.get("N01_NAV_MAX_BODY_AGE", "3.0")):
            push_log("info", "导航栈启动后等待桥接发布 /body_pose；行驶前仍会检查时效")
        pcd = str(loc.get("map_path") or "").strip()
        if not pcd or not os.path.isfile(pcd):
            msg = f"拒绝启动导航：定位 PCD 不可用：{pcd or '未选择'}"
            UI["nav_result"].set_text(msg); push_log("err", msg); return
        if UI.get("nav_pcd") and UI["nav_pcd"].value != pcd:
            UI["nav_pcd"].value = pcd
            push_log("info", f"已自动同步定位地图到导航 PCD：{pcd}")
        try:
            ground = float(UI["nav_ground_z"].value if UI.get("nav_ground_z") else DEFAULT_NAV_GROUND)
        except (TypeError, ValueError):
            ground = DEFAULT_NAV_GROUND
        try:
            plane, xy = await navigation_ground_model(pcd)
        except (ValueError, OSError) as exc:
            msg = f"拒绝启动导航：{exc}"
            UI['nav_result'].set_text(msg); push_log('err', msg); return
        measured_ground = plane.height(*xy)
        if abs(ground-measured_ground) > .05:
            for name in ('nav_ground_z', 'ground_z'):
                if UI.get(name):
                    UI[name].value = round(measured_ground, 3)
            push_log('info', f"检测到地面不同步（{ground:+.3f} m -> {measured_ground:+.3f} m），已自动同步地面")
            ground = measured_ground
        with STATE.lock:
            body_xyz = getattr(STATE, 'body_pose_xyz', None)
        if body_xyz is not None and body_xyz[2] <= measured_ground:
            msg = (f"拒绝启动导航：机体参考点不高于检测地面（高度差 "
                   f"{body_xyz[2]-measured_ground:.3f} m），请检查定位与坐标帧。")
            UI['nav_result'].set_text(msg); push_log('err', msg); return
        _pmodel = str(UI['planning_model'].value or 'urdf') if UI.get('planning_model') else 'urdf'
        env_extra = {
            "N01_NAV_GROUND_Z": f"{plane.c:.6f}",
            "N01_NAV_GROUND_A": f"{plane.a:.8f}",
            "N01_NAV_GROUND_B": f"{plane.b:.8f}",
            "N01_NAV_MAP_MODE": "offline",
            "N01_NAV_PCD": pcd,
            # Headless GUI must not let launch start a dead rviz2. Use the
            # navigation module's standalone RViz button when DISPLAY exists.
            "N01_NAV_RVIZ": "false",
            "N01_NAV_SPEED": str(float(UI['slow_speed'].value or .4)),
            "N01_NAV_FOOTPRINT_MODEL": _pmodel,
        }
        if _pmodel == 'double_cylinder':
            env_extra.update({"N01_NAV_DC_RADIUS": "0.25", "N01_NAV_DC_OFFSET": "0.18",
                              "N01_NAV_ENV_MARGIN": "0.0"})
        identity = await asyncio.to_thread(map_identity, pcd, REPO_ROOT / 'config/n01_sensor_geometry.json')
        env_extra['N01_NAV_MAP_ID'] = identity['sha256'] + ':' + identity['geometry_sha256']
        push_log("info", f"导航启动参数：PCD={pcd} 地面z={plane.a:.6f}x+{plane.b:.6f}y{plane.c:+.6f} 拟合P95={plane.residual:.3f}m rviz=false")
    UI["nav_result"].set_text(f"正在执行导航 {action} …")
    ok, output = await asyncio.to_thread(LIFECYCLE.navigation, action,
                                         env_extra=env_extra)
    if action=='stop' and ok and '保持外部导航不变' in output:
        UI['nav_result'].set_text('未执行停止：'+output)
        notify_user('当前导航不是本GUI启动的，未停止；请从原启动入口停止导航。',type='warning')
        push_log('warn','导航停止未执行：'+output)
        return
    if ok and action in ('start','stop'):
        with STATE.lock:
            STATE.search_grid=None
            if action=='stop':
                STATE.planning_grid=None
                STATE.global_grid=None
                STATE.live_grid=None
                STATE.ref_grid=None
            STATE.grid_seq=getattr(STATE,'grid_seq',0)+1
    if ok and action=='start':
        STATE.nav_speed_mps=float(env_extra['N01_NAV_SPEED'])
        push_log('info', '导航进程已启动；等待 navigation_ready 变 READY 后再点“开始行驶”（桥接通常 5–20 s）')
    notify_user(f"导航 {action} 成功" if ok else f"导航 {action} 失败：{output[-300:]}", type="positive" if ok else "negative")
    UI["nav_result"].set_text(("完成" if ok else "失败") + "\n" + output)
    errors = [line for line in output.splitlines()
              if any(token in line.lower() for token in ("error", "refusing", "timeout", "错误", "失败"))]
    summary = (f"导航 {action} 完成" if ok else
               f"导航 {action} 失败：" + ("；".join(errors[-2:]) or output[-600:]))
    if UI.get("nav_start_summary"):
        _set(UI["nav_start_summary"], summary, COL_OK if ok else COL_ERR)
    if not ok:
        push_log("err", summary)
    push_log("ok" if ok else "err", f"导航 {action} {'完成' if ok else '失败'}；详情见生命周期面板")
    if ok and action == "stop" and stop_posterior_snapshot is not None:
        await _prompt_save_posterior_map(*stop_posterior_snapshot)

async def guarded_navigation_action(action: str):
    if action == 'start':
        return await run_with_busy_guard('navigation', _start_with_fresh_census, navigation_action, action)
    return await run_with_busy_guard('navigation', navigation_action, action)

async def stop_managed_all() -> None:
    await asyncio.to_thread(PROCS.stop, "execution")
    if not await _close_mapping_session():
        UI["nav_result"].set_text("建图保存失败：已保留 bag 和 desk，停止全部已取消。")
        notify_user("建图保存失败，未执行停止全部", type="negative")
        return
    ok, output = await asyncio.to_thread(LIFECYCLE.stop_all)
    UI["nav_result"].set_text(("导航停止完成" if ok else "导航停止有告警") + "\n" + output)
    push_log("ok" if ok else "warn",
             "统一生命周期停止完成" if ok else "统一生命周期停止需检查：" + output[-1200:])
    # “停止全部”后所有 desk 都已关闭，隐藏模式复位，避免残留“建图 desk”。
    if UI.get("mg_mode"):
        with ui_sync_guard("managed-mode") as entered:
            if entered:
                UI["mg_mode"].value = "定位 desk"

async def confirm_stop_managed_all() -> bool:
    """Confirm the global low-frequency shutdown before touching any lifecycle."""
    if not await _confirm("停止全部 GUI 托管模块？建图会先尝试保存，导航与可视化将停止。"):
        return False
    await stop_managed_all()
    return True

def _reviewed_execution_inputs():
    age=STATE.age_of('plan_path');health_age=STATE.age_of('nav_health')
    with STATE.lock:
        health=dict(STATE.nav_health)
        path_ok=(STATE.plan_active and STATE.plan_success_ns>=STATE.plan_goal_ns
                 and age is not None and age<=.4)
    return (health_age is not None and health_age<=1.
            and reviewed_path_continuity(health,path_ok))

def _navigation_pill(moving, ready, mode):
    if moving:
        return "MOVING", "bg-cyan-950 border-cyan-600 text-cyan-200"
    if ready is True:
        return "READY", "bg-emerald-950 border-emerald-600 text-emerald-200"
    if ready is None:
        return ("建图不适用" if mode == "mapping" else "未启动",
                "bg-slate-900 border-slate-600 text-slate-300")
    return "BLOCKED", "bg-red-950 border-red-600 text-red-200"

def _localization_match(loc, mode):
    if mode == "mapping":
        return "建图模式（未启用定位）", MUTED
    ok = bool(loc.get("reloc_ok"))
    label = "已收敛" if ok else "未收敛"
    try:
        fitness = float(loc.get("reloc_fitness"))
    except (TypeError, ValueError):
        return label, COL_OK if ok else COL_WARN
    profile = active_profile()
    color = COL_OK if ok else (COL_ERR if fitness > profile.convergence_threshold else COL_WARN)
    return f"{label} · {format_metric(profile, fitness)}", color

def _nav_ready_state() -> bool | None:
    """navigation_ready 是 nav runtime 的 4 Hz 心跳；心跳停下后缓存值不能再当 READY。"""
    with STATE.lock:
        value = STATE.nav_ready
    age = STATE.age_of("nav_ready")
    if age is None or age > 2.0:
        return None
    return value

def refresh_lifecycle() -> None:
    if not UI.get("life_loc"):
        return
    with STATE.lock:
        loc = dict(STATE.loc); mapping = dict(STATE.mapping)
    loc_running, map_running = _slam_running()
    loc_state = loc.get("session", "—")
    _set(UI["life_loc"], f"{'运行' if loc_running else '停止'} / {loc_state}",
         COL_OK if loc_running else COL_IDLE)
    _set(UI["life_map"], f"{'运行' if map_running else '停止'} / {mapping.get('session', '—')}",
         COL_OK if map_running else COL_IDLE)
    nav_ready = _nav_ready_state()
    _set(UI["life_nav"],
         "READY" if nav_ready is True else ("BLOCKED" if nav_ready is False else "—"),
         COL_OK if nav_ready is True else (COL_ERR if nav_ready is False else MUTED))

def _x_display_works(display: str):
    """Actually probe an X display; DISPLAY being set is not enough."""
    try:
        cp = subprocess.run(["xdpyinfo", "-display", display],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            timeout=2.0, check=False)
        return cp.returncode == 0
    except (FileNotFoundError, subprocess.TimeoutExpired, OSError):
        return None

def _display_info() -> tuple[str, bool, bool]:
    """返回 (说明, 是否可尝试启动, 是否使用 :0 兜底)。

    The GUI log showed rviz2 dying with xcb "could not connect to display"
    while DISPLAY was unset/invalid. Never spawn a native Qt window based only
    on the presence of /tmp/.X11-unix; probe it first.
    """
    disp = os.environ.get("DISPLAY", "").strip()
    if disp:
        works = _x_display_works(disp)
        if works is True:
            return f"DISPLAY={disp}（X 连接正常）", True, False
        if works is False:
            return (f"DISPLAY={disp} 但 X 服务器不可连接（检查 Xauthority/SSH 转发）；"
                    "RViz 不会启动"), False, False
        return (f"DISPLAY={disp}，但系统没有 xdpyinfo，无法验证 X；"
                "为避免起死进程，不启动 RViz"), False, False
    wayland = os.environ.get("WAYLAND_DISPLAY", "").strip()
    xdg = os.environ.get("XDG_RUNTIME_DIR", "").strip()
    if wayland and xdg and os.path.exists(os.path.join(xdg, wayland)):
        return f"WAYLAND_DISPLAY={wayland}", True, False
    if os.path.exists("/tmp/.X11-unix/X0"):
        works = _x_display_works(":0")
        if works is True:
            os.environ["DISPLAY"] = ":0"
            return "DISPLAY 未设置；检测到 X0 并已设置 DISPLAY=:0", True, True
        if works is False:
            return ("检测到 X0 socket，但连接 :0 失败（Xauthority/权限问题）；"
                    "RViz 不会启动"), False, False
    return ("无可用 X/Wayland 显示，RViz2 原生窗口无法弹出；"
            "请在桌面终端设置 DISPLAY/XAUTHORITY，或使用 Foxglove"), False, False

KILL_OPTIONS = {f"/{k}": k for k in sorted(NODE_EXEC_HINTS)}

# ---------------------------------------------------------------------------
# 动作
# ---------------------------------------------------------------------------
async def _confirm(message: str) -> bool:
    if not UI.available:return False
    with ui.dialog() as dlg, ui.card().classes("w-96 gap-3"):
        ui.label(message).classes("text-sm")
        with ui.row().classes("w-full justify-end gap-2"):
            ui.button("取消", on_click=lambda: dlg.submit(False)).props("flat")
            ui.button("确定", on_click=lambda: dlg.submit(True)).props("color=negative")
    dlg.open()
    return bool(await dlg)

UI_EVENTS: queue.Queue = queue.Queue()

# UI event handlers are scheduled as independent tasks by NiceGUI.  Keep one
# process-wide guard per lifecycle family so two browser clicks cannot race the
# same owned process group.  The guarded entry points below always release the
# key, including when the operation raises.
_ACTION_BUSY: set[str] = set()

def _set_action_buttons_enabled(key: str, enabled: bool) -> None:
    button_keys = {
        "slam": ("offline_map_start", "offline_loc_start", "slam_stop", "map_reload"),
        "navigation": ("nav_start", "nav_stop"),
        "quick_align": ("quick_align",),
    }.get(key, ())
    for name in button_keys:
        try:
            button = UI.get(name)
            if button is not None:
                button.set_enabled(enabled)
        except (AttributeError, KeyError, RuntimeError, asyncio.CancelledError):
            pass

async def run_with_busy_guard(key: str, operation, *args, **kwargs):
    """Run one async UI lifecycle operation at a time and always release it."""
    if key in _ACTION_BUSY:
        notify_user("操作正在进行，请勿重复点击", type="info")
        return False
    _ACTION_BUSY.add(key)
    _set_action_buttons_enabled(key, False)
    try:
        return await operation(*args, **kwargs)
    finally:
        _ACTION_BUSY.discard(key)
        _set_action_buttons_enabled(key, True)

def run_with_sync_busy_guard(key: str, operation, *args, **kwargs):
    """Synchronous counterpart used by immediate map-alignment actions."""
    if key in _ACTION_BUSY:
        notify_user("操作正在进行，请勿重复点击", type="info")
        return False
    _ACTION_BUSY.add(key)
    _set_action_buttons_enabled(key, False)
    try:
        return operation(*args, **kwargs)
    finally:
        _ACTION_BUSY.discard(key)
        _set_action_buttons_enabled(key, True)

def _status_cb(ok, text) -> None:
    """工作线程回调：只入队，不直接碰 UI 元素。"""
    if ok is None:
        UI_EVENTS.put(str(text))
    else:
        UI_EVENTS.put(f"{'成功' if ok else '失败'}: {text}")

async def srv_click(name: str) -> None:
    if not STATE.ros_ready:
        notify_user("ROS 未连接", type="negative")
        return
    if name == "deactivate_mapping":
        # Mapping close is a coordinated lifecycle: save PCD, stop bag, stop desk.
        await stop_desk()
        return
    if name == "activate_mapping":
        if not PROCS.running("desk") or PROCS.desk_mode != "mapping":
            notify_user("请先用“启动建图 + 录包”启动建图会话", type="warning")
            return
        if not PROCS.running("bag") and not PROCS.start_bag():
            notify_user("bag 录制启动失败，未激活建图", type="negative")
            return
    desc = LOC_SRV_DESC.get(name) or MAP_SRV_DESC.get(name) or name
    if name == "deactivate_localization":
        extra = "（会停止位姿输出）" if name == "deactivate_localization"\
            else "（自动保存 PCD 后清空内存）"
        if not await _confirm(f"确认调用 {name} {extra}？"):
            return
    WORKER.call_service(name, desc, _status_cb)

def _service_button(name: str, desc: str) -> None:
    """Visible feedback for service buttons; never silently no-op."""
    leaf = name.rsplit("/", 1)[-1]
    push_log("info", f"请求服务：{desc}（{leaf}）")
    if UI.get("loc_svc_result"):
        _set(UI["loc_svc_result"], f"已请求：{desc}", COL_WARN)
    WORKER.call_service(leaf, desc, _status_cb)

def request_enter_tracking() -> None:
    """Refuse locally while relocalization is not matched, with a visible reason."""
    if PROCS.desk_mode in ('mapping', 'fast_lio_mapping') and PROCS.running('desk'):
        notify_user('请先结束建图，再启动定位并进入跟踪', type='info')
        return
    with STATE.lock:
        loc = dict(STATE.loc)
    ok = loc.get("reloc_ok")
    fit = loc.get("reloc_fitness")
    profile = active_profile()
    threshold = profile.convergence_threshold
    if ok is not True or fit is None or float(fit) > threshold:
        msg = (f"进入跟踪被拒绝：reloc_ok={ok}, {profile.metric_name}="
               f"{'—' if fit is None else f'{float(fit):.5f}'}，阈值 {threshold}。"
               "请先修正初始位姿/地图并等待重定位匹配。")
        if UI.get("loc_track_result"):
            _set(UI["loc_track_result"], msg, COL_ERR)
        push_log("warn", msg)
        notify_user(msg, type="warning")
        return
    if not profile.has_vendor_services:
        msg = f"FAST-LIO2 已自动进入 tracking（RMSE={float(fit):.5f} m）"
        if UI.get("loc_track_result"):
            _set(UI["loc_track_result"], msg, COL_OK)
        notify_user(msg, type="positive")
        return
    if UI.get("loc_track_result"):
        _set(UI["loc_track_result"], "重定位已通过，正在进入跟踪…", COL_OK)
    WORKER.call_service("enter_tracking", "进入跟踪", _status_cb)

def send_initialpose() -> None:
    if not STATE.ros_ready:
        notify_user("ROS 未连接", type="negative")
        return
    x = UI["ip_x"].value or 0.0
    y = UI["ip_y"].value or 0.0
    yaw = math.radians(UI["ip_yaw"].value or 0.0)
    WORKER.request_initialpose(float(x), float(y), float(yaw), UI["ip_frame"].value)
    UI["ip_result"].set_text("已排队发布")

def _prior_alignment_can_apply(scene, odom):
    scene_age = STATE.age_of("scene_status")
    odom_age = STATE.age_of("odom")
    pose_age = STATE.age_of("pose")
    if (scene_age is None or scene_age > 2.0 or scene.get("prior_alignment_fresh") is not True
            or pose_age is None or pose_age > 1.0
            or odom_age is None or odom_age > .3 or not odom
            or odom.get("frame") != "odom" or odom.get("child_frame") != "base_link"):
        return False
    stamp = odom.get("stamp_ns", 0)
    if not (-.1 <= (time.time_ns() - stamp) / 1e9 <= .3
            and math.hypot(*odom["linear"][:2]) <= .01 and abs(odom["angular"][2]) <= .02):
        return False
    if not PROCS.running("execution"):
        return True
    feedback = TASK_STATE.feedback
    return (
        time.monotonic() - feedback.get("received_at", 0.) <= .5
        and feedback.get("state") in (
            "ARRIVED", "IDLE", "DISABLED", "WAITING_FOR_REPLAN", "WAITING_FOR_FEEDBACK", "SAFETY_HOLD", "PAUSED")
        and abs(float(feedback.get("cmd_linear_x", 0.) or 0.)) < .01
        and abs(float(feedback.get("cmd_angular_z", 0.) or 0.)) < .01
    )

def quick_align_to_prior() -> None:
    """One-click fast scan-to-prior alignment using GridMap's 2-D correlative matcher."""
    if not STATE.ros_ready:
        notify_user("ROS 未连接", type="negative")
        return
    with STATE.lock:
        sc = dict(getattr(STATE, "scene_status", {}) or {})
        pose = STATE.pose
        odom = getattr(STATE, "odom_snapshot", None)
    if pose is None:
        notify_user("当前无有效位姿，请先启动定位", type="warning")
        return
    if not _prior_alignment_can_apply(sc, odom):
        notify_user("请停车并等待新的扫描重合评估和底盘反馈", type="warning")
        return
    corr = sc.get("align_correction_xyyaw")
    raw_inl = float(sc.get("prior_inlier_ratio", 1.0) or 0.0)
    aln_inl = float(sc.get("aligned_inlier_ratio", raw_inl) or 0.0)
    ready = bool(sc.get("align_suggestion_ready", False))
    if not isinstance(corr, (list, tuple)) or len(corr) < 3:
        notify_user("尚未收到导航栅格的先验重合度评估（请先启动导航）", type="warning")
        return
    dx, dy, dyaw = float(corr[0]), float(corr[1]), float(corr[2])
    shift = math.hypot(dx, dy)
    if not ready and shift < 0.08 and abs(dyaw) < 0.025:
        notify_user(f"当前扫描与底图重合率 {raw_inl * 100:.0f}%，位姿已对齐，无需校正", type="positive")
        return
    if not ready or not all(math.isfinite(v) for v in (dx, dy, dyaw)):
        notify_user("底图匹配尚未产生可靠的校正建议", type="warning")
        return
    nx = float(pose[0]) + dx
    ny = float(pose[1]) + dy
    nyaw = math.atan2(math.sin(float(pose[2]) + dyaw), math.cos(float(pose[2]) + dyaw))
    if UI.get("ip_x"):
        UI["ip_x"].value = round(nx, 3)
    if UI.get("ip_y"):
        UI["ip_y"].value = round(ny, 3)
    if UI.get("ip_yaw"):
        UI["ip_yaw"].value = round(math.degrees(nyaw), 1)
    frame = UI["ip_frame"].value if UI.get("ip_frame") else "map"
    WORKER.request_initialpose(nx, ny, nyaw, frame)
    msg = (
        f"已发送快速对齐位姿：Δ=({dx:+.2f}m, {dy:+.2f}m, {math.degrees(dyaw):+.1f}°) · "
        f"底图重合率 {raw_inl * 100:.0f}%→{aln_inl * 100:.0f}%"
    )
    if UI.get("ip_result"):
        UI["ip_result"].set_text(msg)
    push_log("ok", msg)
    notify_user(msg, type="positive")

def guarded_quick_align_to_prior():
    return run_with_sync_busy_guard('quick_align', quick_align_to_prior)

_LAST_POSE_STORE = LastPoseStore(
    Path(os.environ.get("N01_RUNTIME_ROOT", str(REPO_ROOT.parent / "n01_runtime"))) / "last_known_pose.json"
)

def _backend_coordinator_step() -> None:
    mode = effective_session_mode()
    COORDINATOR.persist_last_reliable_pose(
        STATE, mode, _LAST_POSE_STORE, _active_fitness_threshold(), loc_converged)
    COORDINATOR.maybe_auto_align_to_prior(
        STATE, mode, _prior_alignment_can_apply, WORKER.request_initialpose, push_log)
    COORDINATOR.maybe_auto_sync_nav_context(STATE, mode, _fit_nav_ground, push_log)

def _persist_last_reliable_pose() -> None:
    fallback = ''
    if getattr(UI, 'available', True):
        fallback = getattr(UI.get('map_path'), 'value', '') or getattr(UI.get('nav_pcd'), 'value', '')
    COORDINATOR.persist_last_reliable_pose(
        STATE, effective_session_mode(), _LAST_POSE_STORE, _active_fitness_threshold(), loc_converged,
        fallback_map_path=fallback)

def _maybe_auto_align_to_prior() -> None:
    COORDINATOR.maybe_auto_align_to_prior(
        STATE, effective_session_mode(), _prior_alignment_can_apply, WORKER.request_initialpose, push_log)

FAST_LIO_RMSE_THRESHOLD = FAST_LIO_PROFILE.convergence_threshold

def _clear_fast_status_locked():
    STATE.fast_lio_relocalization = {}
    STATE.recv_t.pop("fast_lio_relocalization", None)

def _observed_nodes():
    return {row["name"] for row in getattr(STATE, "node_rows", ())
            if row.get("count", 1) and row.get("name")}

_selected_backend = BACKEND_VENDOR

def _backend_changed(event):
    global _selected_backend
    if ui_callback_allowed("slam-backend"):
        _selected_backend = event.value
        refresh_backend_descriptions()

def active_backend() -> str:
    selected = _selected_backend
    if getattr(UI, "available", True):
        selected = getattr(UI.get("slam_backend"), "value", selected)
    age = getattr(STATE, "age_of", lambda key: None)("fast_lio_relocalization")
    return resolve_runtime_backend(
        getattr(PROCS, "desk_mode", ""), getattr(PROCS, "running", lambda key: False)("desk"),
        _observed_nodes(), age is not None and age <= 4.0,
        getattr(STATE, "loc_node_up", False), getattr(STATE, "map_node_up", False),
        "fast_lio" if selected in (BACKEND_FAST_LIO, "fast_lio") else "vendor")

def active_profile() -> BackendProfile:
    return profile_for(active_backend())

def _slam_running():
    profile = active_profile()
    names = _observed_nodes()
    desk = PROCS.desk_mode if PROCS.running("desk") else ""
    loc = bool(names.intersection(profile.loc_nodes))
    mapping = bool(names.intersection(profile.map_nodes))
    if profile.id == "fast_lio":
        # The frontend also runs during localization and the adapter in both modes.
        mode = effective_session_mode()
        if not mode and mapping:
            mode = "localization" if "/n01_fast_lio_relocalizer" in names else "mapping"
        loc = loc and mode != "mapping"
        mapping = mapping and mode != "localization"
    return (STATE.loc_node_up or loc or desk in ("loc", "fast_lio_loc"),
            STATE.map_node_up or mapping or desk in ("mapping", "fast_lio_mapping"))

def _active_fitness_threshold() -> float:
    return active_profile().convergence_threshold

def _fast_lio_backend_selected() -> bool:
    return active_profile().id == "fast_lio"

def _mission_notice(msg, level):
    kind = {"success": "positive", "error": "negative"}.get(level, level)
    notify_user(msg, type=kind)

def _report_localization(msg, level):
    color = {"warning": COL_WARN, "success": COL_OK, "error": COL_ERR}[level]
    if UI.get("ip_result"):
        UI["ip_result"].set_text(msg)
    if UI.get("loc_track_result"):
        _set(UI["loc_track_result"], msg, color)

def _report_candidate(cand):
    frame = UI["ip_frame"].value if UI.get("ip_frame") else "map"
    for key, value in (("ip_x", round(cand.x, 3)), ("ip_y", round(cand.y, 3)),
                       ("ip_yaw", round(math.degrees(cand.yaw), 1))):
        if UI.get(key):
            UI[key].value = value
    return frame

configure_mission_backend(MissionBackendRuntime(
    get_state=lambda: STATE, get_task=lambda: TASK_STATE,
    get_processes=lambda: PROCS, get_worker=lambda: WORKER,
    repo_root=REPO_ROOT, transform_path=STATIC_TF_PARAMS,
    push_log=lambda level, msg: push_log(level, msg),
    route_status=lambda msg: _teach_view(msg),
    publish_motion_events=lambda events: publish_motion_events(events),
    active_backend=lambda: active_backend(), active_profile=lambda: active_profile(),
    get_map_path=lambda: str((UI["map_path"].value if UI.get("map_path") else "") or "").strip(),
    get_pose_store=lambda: _LAST_POSE_STORE,
    get_saved_route=lambda: TEACH_SESSION.loaded,
    get_grid=lambda: _GRID_BASE_PTS.get("base_grid"),
    load_grid=lambda path: load_occupancy_base_for_pcd(path),
    report_candidate=_report_candidate, report_localization=_report_localization,
    notice=_mission_notice,
))

async def run_auto_relocalization(auto_enter_tracking=True, *, after_load=False) -> bool:
    return await mission_backend.run_auto_relocalization(auto_enter_tracking, after_load=after_load)

async def _on_auto_reloc_click() -> None:
    await run_auto_relocalization(auto_enter_tracking=True)

async def _auto_reloc_after_load() -> None:
    await run_auto_relocalization(after_load=True)

def rsp_unavailable_message(snapshot):
    processes=[p for p in snapshot if 'robot_state_publisher' in p.get('cmd','')]
    if processes:
        pids=', '.join(str(p['pid']) for p in processes)
        return (f'底盘 RSP 进程存在（PID {pids}），但当前 ROS 图未发现其节点；'
                '请检查 ROS 域和 DDS 通信，并从桌面入口恢复底盘模型发布。'
                '保持“不启动 SLAM 的 RSP”勾选，避免重复模型。')
    return ('未发现底盘 RSP 进程，请先从桌面入口启动底盘并等待 ROS 节点与传感器 TF 就绪。'
            '保持“不启动 SLAM 的 RSP”勾选；GUI 不会补起第二套模型。')

async def start_desk() -> bool | None:
    """Start the selected desk; lifecycle_start_slam owns the result toast."""
    if not UI["mg_enable"].value:
        push_log("warn", "请先勾选“启用节点管理”")
        return False
    mode = "loc" if UI["mg_mode"].value == "定位 desk" else "mapping"
    with STATE.lock:
        loc_up, map_up = STATE.loc_node_up, STATE.map_node_up
    # 互斥：目标节点已在跑，或另一模式的节点在跑
    if mode == "loc" and map_up:
        push_log("err", "互斥阻止：mapping_lite_node 在运行，请先停建图")
        return False
    if mode == "mapping" and loc_up:
        push_log("err", "互斥阻止：localization_lite_node 在运行，请先停定位")
        return False
    if (mode == "loc" and loc_up) or (mode == "mapping" and map_up):
        push_log("warn", "目标节点已在运行（可能由外部终端启动）")
        return False
    skip_rsp = True
    with STATE.lock:
        rows = list(STATE.node_rows)
        census_at = STATE.census_at
    if not census_at or time.monotonic() - census_at > 15.0:
        push_log("err", "启动 desk 前节点普查不可用/已过期：请稍等再试")
        return False
    residue = [r["name"] for r in rows
               if r["name"] in DESK_CHAIN_NODES and r.get("count", 0) > 0
               and not (skip_rsp and r["name"] == "/robot_state_publisher")]
    if residue:
        push_log("err", f"拒绝启动：前置链节点已在位 {residue}，"
                        f"再起一套会让 /imu/data、/tf_static 出现双源")
        if residue == ["/robot_state_publisher"] and not skip_rsp:
            msg = ("图里的 robot_state_publisher 是地盘 hive2_driver 的（机身根模型）。"
                   "请勾选“不启动 SLAM 的 RSP”，或先停掉地盘 RSP。")
        else:
            msg = (f"{', '.join(residue)} 已在运行（可能是上次残留）。先到“节点体检”页"
                   f"停止；未托管残留请回到原启动终端正常 Ctrl+C，再启动。")
        return False
    if skip_rsp:
        # Desktop owns the model; an alive OS process is not proof of ROS health.
        with STATE.lock:
            rsp_count = next((r["count"] for r in STATE.node_rows
                              if r["name"] == "/robot_state_publisher"), 0)
        if rsp_count < 1:
            message=rsp_unavailable_message(await asyncio.to_thread(_ps_snapshot))
            push_log('err', '拒绝启动：'+message)
            return False
    label = "定位 desk（localization_lite_node）" if mode == "loc" else "建图 desk（mapping_lite_node）"
    rsp_note = ("\n\nRSP：不启动 SLAM 自带 RSP，使用地盘 hive2_driver 的 "
                "base_link→lidar_link（地面帧动态估计）。" if skip_rsp else
                "\n\nRSP：仍使用桌面底盘，项目不启动第二套模型发布者。")
    msg = (f"将启动 {label}，同时启动 IMU 互补滤波和 cloud_preprocessor；使用桌面已启动的雷达与底盘。"
           f"{rsp_note}\n\n同时拉起 n01_localization_adapter 和 "
           "n01_live_scan_bridge，使 /body_pose 直接可供导航。"
           "\n\n定位与建图互斥，同一时刻只能运行一个。")
    if mode == "mapping" and getattr(PROCS, 'slam_selection', {}).get('record_bag', True):
        msg += ("\n\n同时开始 ros2 bag 录制；结束建图会先保存 PCD，"
                "再停止录包和 desk。")
    msg += "\n\n确认？"
    if await _confirm(msg):
        if ProcManager.start_desk(PROCS, mode, skip_rsp=skip_rsp,
                                  record_bag=getattr(PROCS, 'slam_selection', {}).get('record_bag', True)):
            return True
        else:
            return False
    return None

def _apply_saved_map(result):
    if result is None:
        return
    path, ground_model = result
    _refresh_saved_map_selector(path)
    if UI.get('nav_pcd'):
        UI['nav_pcd'].value = path
    if ground_model is not None:
        plane, ref_xy = ground_model
        with STATE.lock:
            STATE.ground_model = (plane, ref_xy)
        for name in ('nav_ground_z', 'ground_z'):
            if UI.get(name):
                UI[name].value = round(plane.height(*ref_xy), 3)
        push_log('ok', f'新地图地面与安装模型已保存：{path}.n01.json；定位和导航已选择此图')

async def _close_mapping_session() -> bool:
    """Save mapping PCD first, then stop an optional bag and report success."""
    with STATE.lock:
        mode = PROCS.desk_mode
        session = str(STATE.mapping.get("session", "")).lower()
        saved_xy = STATE.pose[:2] if STATE.pose else None
        saved_body_z = STATE.pose_z
    if mode == "mapping" and session == "mapping" and PROCS.running("desk"):
        if UI.get("svc_result"):
            UI["svc_result"].set_text("正在结束建图：保存 PCD（可能需要几十秒）…")
        ok, text = await asyncio.to_thread(PROCS.deactivate_mapping)
        if UI.get("svc_result"):
            UI["svc_result"].set_text(
                ("建图保存成功" if ok else "建图保存失败") + "\n" + text[-3000:])
        push_log("ok" if ok else "err",
                 "建图 PCD 已保存" if ok else "建图 PCD 保存失败，保留 desk 和可选录包以便重试")
        if not ok:
            return False
        _apply_saved_map(await asyncio.to_thread(_finalize_vendor_map, text, saved_xy, saved_body_z))
    elif mode == "fast_lio_mapping":
        if UI.get("svc_result"):
            UI["svc_result"].set_text(
                "正在保存 FAST-LIO2 PCD（完成后再停止 bag/进程）…")
        ok, text = await asyncio.to_thread(PROCS.save_fast_lio_map)
        if UI.get("svc_result"):
            UI["svc_result"].set_text(
                ("FAST-LIO2 PCD 保存成功" if ok else "FAST-LIO2 PCD 保存失败")
                + "\n" + text[-3000:])
        push_log("ok" if ok else "err",
                 "FAST-LIO2 PCD 已保存" if ok else
                 "FAST-LIO2 PCD 保存失败，保留 bag/desk 以便重试")
        if not ok:
            return False
    # rosbag2 must receive SIGINT before its parent desk goes away.
    await asyncio.to_thread(PROCS.stop, "bag")
    return True

async def stop_desk() -> None:
    if not UI["mg_enable"].value:
        notify_user("请先勾选“启用节点管理”", type="warning")
        return
    with STATE.lock:
        mode = PROCS.desk_mode
    if mode in ("mapping", "fast_lio_mapping"):
        if not await _confirm(
                "先停止自动行驶与导航，再结束当前会话。\n"
                "保存建图 PCD，并结束已启用的同步录包。\n"
                "底盘、雷达和桌面RSP保持独立运行。\n\n确认？"):
            return
        if PROCS.running("execution") or _nav_ready_state() is True or _node_present("/scan_planner_node"):
            await stop_navigation_motion()
            await stop_navigation_module()
        if not await _close_mapping_session():
            notify_user("建图保存失败：desk 和已启用的录包仍保留，请检查后重试", type="negative")
            return
        saved_xy_fl = None
        saved_body_z_fl = None
        if mode == "fast_lio_mapping":
            with STATE.lock:
                saved_xy_fl = STATE.pose[:2] if STATE.pose else (0.0, 0.0)
                saved_body_z_fl = STATE.pose_z
        await asyncio.to_thread(PROCS.stop, "desk")
        await asyncio.to_thread(PROCS.stop, "rviz")
        if mode == "fast_lio_mapping":
            fl_pcd = getattr(PROCS, "fast_lio_map_path", "") or (
                str(UI["fast_lio_map"].value or "").strip() if UI.get("fast_lio_map") else DEFAULT_FAST_LIO_MAP
            )
            if fl_pcd and os.path.isfile(fl_pcd) and os.path.getsize(fl_pcd) > 0:
                _apply_saved_map(await asyncio.to_thread(
                    _finalize_saved_map_pcd,
                    fl_pcd, saved_xy_fl, saved_body_z_fl,
                    slam_tracking_frame='imu_link',
                    archive_dir=Path(SLAM_MAPS_DIR),
                    archive_prefix='fast_lio',
                    clean_pcd=True,
                ))
            else:
                push_log("warn", f"FAST-LIO2 已退出，但未找到非空输出 PCD：{fl_pcd}")
        # 复位隐藏的模式控件：否则后续任何仍直接调用 start_desk() 的入口
        # 都会沿用“建图 desk”这个残留值（曾经导致“① 启动定位节点”误起建图栈）。
        if UI.get("mg_mode"):
            UI["mg_mode"].value = "定位 desk"
        notify_user("会话已结束；建图任务按配置保存，desk/RViz 已停止", type="positive")
        return
    nav_live = _nav_ready_state() is True or _node_present("/scan_planner_node")
    # 最常见状态是“导航已停、bridge 仍随定位栈存活”：此时 nav_ready 心跳已停、
    # scan_planner_node 已被停止脚本清掉，只看 nav_live 会漏掉 bridge 探测。
    bridge_up = _node_present("/n01_live_scan_bridge")
    if nav_live or bridge_up:
        if nav_live:
            warn = ("导航栈仍在运行。定位 desk 进程组同时承载导航桥接"
                    "（/cloud、/body_pose），\n"
                    "停止定位会让导航立即 BLOCKED 并留下依赖残留。\n\n"
                    "建议先“停止导航”。仍要停止定位吗？")
        else:
            warn = ("导航已停止，但 n01_live_scan_bridge 仍由定位 desk 承载"
                    "（/cloud、/body_pose 由它提供）。\n"
                    "停止定位只移除此 GUI 启动的桥接；底盘和 Livox 保持运行。\n\n"
                    "之后要单独启动导航时需先重新启动定位 desk。仍要停止定位吗？")
        if not await _confirm(warn):
            return
    stop_msg = "确认停止当前 desk 进程？（会中断定位/建图输出"
    if bridge_up:
        stop_msg += "，并移除本 GUI 的 n01_live_scan_bridge 桥接；底盘和雷达不受影响"
    stop_msg += "）"
    if await _confirm(stop_msg):
        await asyncio.to_thread(PROCS.stop, "desk")
        await asyncio.to_thread(PROCS.stop, "rviz")
        # 停止后复位隐藏模式，避免 mg_mode 残留影响后续启动入口。
        if UI.get("mg_mode"):
            UI["mg_mode"].value = "定位 desk"

async def guarded_stop_desk():
    return await run_with_busy_guard('slam', stop_desk)

async def start_rviz() -> None:
    _text, available, _fallback = _display_info()
    if not available:
        push_log("err", f"RViz2 无法启动：{_text}")
        notify_user(_text, type="negative")
        return
    mode = "loc" if UI["viz_mode"].value == "定位视图" else "mapping"
    if await _confirm("将启动 RViz2 原生窗口（走 vendor 的 vis_world 启动脚本，内部自动 source）。确认？"):
        PROCS.start_rviz(mode)

async def stop_rviz() -> None:
    threading.Thread(target=PROCS.stop, args=("rviz",), daemon=True).start()

async def start_bridge() -> None:
    if await _confirm("将启动 Foxglove Bridge（0.0.0.0:8765），"
                      "浏览器用 Foxglove Studio 连接。确认？"):
        PROCS.start_bridge()

async def stop_bridge() -> None:
    threading.Thread(target=PROCS.stop, args=("foxglove",), daemon=True).start()

# ---- 节点体检动作 ----
KILL_EVENTS: queue.Queue = queue.Queue()

def _allow_external() -> bool:
    return bool((UI.get("kill_external_nodes") and UI["kill_external_nodes"].value)
                or (UI.get("kill_external") and UI["kill_external"].value))

def _plan_lines(plan: dict, allow_external: bool = False) -> list[str]:
    out = []
    for r in plan.get("launch") or []:
        out.append(f"launch  pid {r['pid']:<6} {r['cmd'][:110]}")
    for r in plan.get("killable") or []:
        out.append(f"进程    pid {r['pid']:<6} {r['cmd'][:110]}")
    for r in plan.get("unmanaged") or []:
        note = "  ← 已勾选：将停止" if allow_external else "  ← 只展示，不会停止"
        out.append(f"外部进程 pid {r['pid']:<6} {r['cmd'][:110]}{note}")
    for r in plan.get("protected") or []:
        out.append(f"受保护  pid {r['pid']:<6} {r['cmd'][:110]}  ← 不会停止")
    return out

async def _confirm_detail(title: str, lines: list[str]) -> bool:
    with ui.dialog() as dlg, ui.card().classes("w-[42rem] gap-3"):
        ui.label(title).classes("text-sm font-semibold")
        ui.label("\n".join(lines)).classes(
            "text-xs font-mono whitespace-pre-wrap break-all max-h-72 overflow-auto")
        with ui.row().classes("w-full justify-end gap-2"):
            ui.button("取消", on_click=lambda: dlg.submit(False)).props("flat")
            ui.button("确认停止", on_click=lambda: dlg.submit(True)).props("color=negative")
    dlg.open()
    return bool(await dlg)

def refresh_census_now() -> None:
    if not STATE.ros_ready:
        notify_user("ROS 未连接", type="negative")
        return
    WORKER.force_census()
    notify_user("已请求重新普查，约 2 秒内刷新")

async def show_kill_plan() -> None:
    name = UI["kill_target"].value
    if not name:
        notify_user("先选一个节点", type="warning")
        return
    plan = await asyncio.to_thread(node_kill_plan, name)
    if not plan["supported"]:
        notify_user("该节点不在可停止白名单内", type="warning")
        return
    lines = _plan_lines(plan, _allow_external()) or ["（没有找到对应的宿主进程）"]
    with ui.dialog() as dlg, ui.card().classes("w-[42rem] gap-3"):
        ui.label(f"{name} 的宿主进程").classes("text-sm font-semibold")
        ui.label("\n".join(lines)).classes(
            "text-xs font-mono whitespace-pre-wrap break-all max-h-72 overflow-auto")
        ui.button("关闭", on_click=dlg.close).props("flat")
    dlg.open()

async def kill_selected() -> None:
    override = (UI["kill_name"].value or "").strip() if UI.get("kill_name") else ""
    name = override or UI["kill_target"].value
    if not name:
        notify_user("先选一个节点，或输入节点名", type="warning")
        return
    if not STATE.ros_ready:
        notify_user("ROS 未连接", type="negative")
        return
    allow_external = _allow_external()
    plan = await asyncio.to_thread(node_kill_plan, name)
    if not plan["supported"]:
        notify_user("节点名太短或无法匹配，拒绝停止", type="warning")
        return
    targets = list(plan["killable"]) + (list(plan["unmanaged"]) if allow_external else [])
    if not targets:
        msg = ("检测到外部管理的进程；勾选“允许停止外部进程”后可强制停止，"
               "或回到原启动终端 Ctrl+C。" if plan["unmanaged"] else
               ("没有找到可停止的宿主进程（节点可能已退出，或进程属于其他用户）"
                if plan["procs"] else "按进程名没有匹配到该节点"))
        push_log("warn", f"{name}: {msg}")
        notify_user(msg, type="warning")
        return
    lines = _plan_lines(plan, allow_external)
    lines.append("")
    if allow_external and plan["unmanaged"]:
        lines.append("！勾选已包含外部进程：这些进程不是本 GUI 启动的，")
        lines.append("！原启动终端可能立刻把它们重新拉起；停止后请自行确认来源。")
    if not plan["known"]:
        lines.append(f"！'{name}' 不在预置节点表内，按命令行包含该名称匹配。")
    if plan["protected"]:
        lines.append("保护名单命中，将跳过：" + ", ".join(str(r["pid"]) for r in plan["protected"]))
    lines.append("停止顺序：SIGINT，等待 3 秒，仍存活时对确认的 PID 升级 SIGKILL。")
    lines.append("这会中断该节点当前的定位/建图/导航输出。")
    if not await _confirm_detail(f"停止 {name}？", lines):
        return
    UI["kill_result"].set_text(f"{time.strftime('%H:%M:%S')} 停止 {name} 中…")
    threading.Thread(target=_kill_worker, args=(name, allow_external), daemon=True).start()

def _kill_worker(name: str, include_external: bool = False) -> None:
    try:
        execute_node_kill(name, include_external)
    except Exception as exc:  # noqa: BLE001
        push_log("err", f"{name}: 停止异常 {exc}")
    finally:
        WORKER.force_census()
        KILL_EVENTS.put(f"{time.strftime('%H:%M:%S')} {name} 停止流程结束（看页底日志）")

def _orphan_lines(targets: list[dict]) -> list[str]:
    return [f"{_fmt_proc(t):<32} {t['cmd'][:100]}" for t in targets]

async def show_orphans() -> None:
    targets = await asyncio.to_thread(collect_unmanaged_residue)
    if not targets:
        UI["orphan_result"].set_text("没有发现疑似未托管残留")
        notify_user("没有发现疑似未托管残留", type="positive")
        return
    lines = _orphan_lines(targets)
    lines.append("")
    lines.append("安全提示：这些进程未被当前 GUI 生命周期管理器登记。")
    lines.append("本 GUI 不会自动终止它们；请从原启动终端 Ctrl+C，或由对应服务管理器停止。")
    with ui.dialog() as dlg, ui.card().classes("w-[42rem] gap-3"):
        ui.label(f"疑似未托管残留 {len(targets)} 个（只读检查）").classes("text-sm font-semibold")
        ui.label("\n".join(lines)).classes(
            "text-xs font-mono whitespace-pre-wrap break-all max-h-72 overflow-auto")
        ui.button("关闭", on_click=dlg.close).props("flat")
    dlg.open()

# ---------------------------------------------------------------------------
# 刷新
# ---------------------------------------------------------------------------
def _age_text(key: str) -> str:
    age = STATE.age_of(key)
    if age is None:
        return "无数据"
    return f"{age * 1000:.0f} ms" if age < 0.5 else f"{age:.1f} s"

NODE_CATEGORIES = ["底盘与执行", "传感器", "建图定位", "适配器", "导航规划",
                   "TF与机器人模型", "可视化与GUI", "其他"]

def node_category(name: str) -> tuple[str, str]:
    """Classify observed nodes; category never grants permission to stop them."""
    short = name.rsplit("/", 1)[-1].lower()
    if short in ("n01_localization_adapter", "n01_live_scan_bridge",
                 "n01_fast_lio_pose_adapter", "n01_fast_lio_odometry_adapter"):
        return "适配器", "位姿/状态归一或导航点云桥接"
    if short in ("robot_state_publisher", "static_tf_publisher_node",
                 "static_transform_publisher", "joint_state_publisher") or "transform_publisher" in short:
        return "TF与机器人模型", "机体/传感器坐标关系"
    if any(token in short for token in ("rviz", "foxglove", "gui", "console")):
        return "可视化与GUI", "操作与可视化"
    if short=="n01_navigation_controller" or "traj_tracker" in short or "execution" in short:
        return "底盘与执行", "轨迹执行（涉及运动输出）"
    if (short.startswith("n01_live_") or short in
            ("scan_planner_node", "n01_trajectory_display", "n01_static_map", "n01_hive2_trajectory_monitor")):
        return "导航规划", "静态地图/规划/门控/轨迹评估"
    if any(token in short for token in ("localization", "mapping", "fastlio", "relocaliz", "slam3d")):
        return "建图定位", "地图构建或地图定位"
    if any(token in short for token in ("livox", "imu", "lpms", "lidar", "complementary", "hipnuc")):
        return "传感器", "雷达/IMU驱动与预处理"
    if any(token in short for token in ("controller", "chassis", "wheel", "steer", "ethercat",
                                       "joy", "teleop", "battery", "traj_tracker", "execution")):
        return "底盘与执行", "运控/执行/遥控/底盘状态"
    return "其他", "未识别，按完整节点名核对来源"

def node_management_rows(rows, pubs):
    category = UI["node_category"].value if UI.get("node_category") else "全部"
    query = str(UI["node_search"].value or "").strip().lower() if UI.get("node_search") else ""
    result = []
    for row in rows:
        group, role = node_category(row["name"])
        item = dict(row, category=group, role=role)
        item["topics"] = " · ".join(t for t, names in pubs.items() if row["name"] in names) or "—"
        item["management"] = ("GUI受管停止计划" if row.get("killable") else
                              "导航统一入口" if group == "导航规划" else "外部/受保护，原入口管理")
        if category != "全部" and category != group:
            continue
        if query and query not in (item["name"] + item["owner"] + item["topics"]).lower():
            continue
        result.append(item)
    return result

def select_node_detail(event) -> None:
    name = event.value
    with STATE.lock:
        STATE.node_detail_target = name
        STATE.node_detail = "正在读取所选节点的话题接口…" if name else "选择节点查看发布/订阅接口。"
    if name and UI.get("kill_target"):
        UI["kill_target"].value = name
    WORKER.force_census()

def refresh_health() -> None:
    """节点普查结果 → 状态页横幅 + 体检页表格。1 Hz，纯 UI 更新。"""
    if UI.get("kill_result"):
        try:
            while True:
                UI["kill_result"].set_text(KILL_EVENTS.get_nowait())
        except queue.Empty:
            pass

    with STATE.lock:
        rows = [dict(r) for r in STATE.node_rows]
        dups = list(STATE.dup_groups)
        pubs = {k: list(v) for k, v in STATE.topic_pubs.items()}
        at = STATE.census_at
        ready = STATE.ros_ready
    when = time.strftime("%H:%M:%S", time.localtime(
        time.time() - max(0.0, time.monotonic() - at))) if at else "—"

    orphans = [r["name"] for r in rows if "孤儿" in r["state"]]
    if UI.get("dup_banner"):
        if not ready:
            txt, color = "ROS 未连接，无法普查", COL_ERR
        elif not at:
            txt, color = "普查中…（首次约 2 秒）", COL_WARN
        elif dups or orphans:
            bits = []
            if dups:
                bits.append(f"⚠ 发现 {len(dups)} 组重名节点：{', '.join(dups)}")
            if orphans:
                bits.append(f"未托管残留（父进程已死）：{', '.join(orphans)}")
            txt = ("；".join(bits)
                   + f"（{when}，共 {len(rows)} 个节点）→ 在节点管理中核对归属")
            color = COL_ERR if dups else COL_WARN
        else:
            txt = f"✓ {len(rows)} 个节点，无重名（{when}）"
            color = COL_OK
        _set(UI["dup_banner"], txt, color)

    if not _diagnostics_tab_active():
        return
    node_tbl = UI.get("health_nodes")
    if node_tbl is not None:
        # 控制台“诊断”页放的是标签，旧体检页放的是表格；两者都兼容。
        if hasattr(node_tbl, "rows"):
            visible_rows = node_management_rows(rows, pubs)
            if node_tbl.rows != visible_rows:
                node_tbl.rows = visible_rows
                node_tbl.update()
        else:
            _set(node_tbl, f"{len(rows)} 个节点", TEXT)
    if UI.get("node_category_summary"):
        totals = Counter(node_category(r["name"])[0] for r in rows)
        _set(UI["node_category_summary"], " · ".join(
            f"{category} {totals.get(category, 0)}" for category in NODE_CATEGORIES))
    if UI.get("node_detail_select"):
        options = sorted(r["name"] for r in rows)
        selector = UI["node_detail_select"]
        if selector.options != options:
            selector.set_options(options, value=selector.value if selector.value in options else None)
    if UI.get("node_detail"):
        with STATE.lock:
            detail = getattr(STATE, "node_detail", None)
        if detail:
            _set(UI["node_detail"], detail)
    if UI.get("health_count"):
        _set(UI["health_count"], f"节点 {len(rows)} 个", TEXT)
    if UI.get("health_dup"):
        _set(UI["health_dup"],
             f"重名 {len(dups)} 组" + (f"：{', '.join(dups)}" if dups else "")
             + (f" / 未托管残留 {len(orphans)} 个" if orphans else ""),
             COL_ERR if dups else (COL_WARN if orphans else COL_OK))

    ttable = UI.get("health_topics")
    if ttable is not None and pubs:
        trows = []
        for topic in CENSUS_TOPICS:
            names = pubs.get(topic, [])
            if not names:
                state = "× 无发布者"
            elif len(names) > 1:
                state = "TF多发布者，需核对边" if topic in ("/tf", "/tf_static") else "⚠ 多源"
            else:
                state = "✓ 正常"
            trows.append({"topic": topic, "n": len(names), "state": state,
                          "pubs": ", ".join(names) or "—"})
        if hasattr(ttable, "rows"):
            if ttable.rows != trows:
                ttable.rows = trows
                ttable.update()
        else:
            # 诊断页这里是 label（没有 .rows），label 分支必须自己把“多源”
            # 说出来，否则 /imu/data 双发布者这类事故在 GUI 里完全不可见。
            n_ok = sum(1 for names in pubs.values() if names)
            multi = [t for t in CENSUS_TOPICS if len(pubs.get(t, [])) > 1
                     and t not in ("/tf", "/tf_static")]
            text = f"{n_ok}/{len(CENSUS_TOPICS)} 有发布者"
            if multi:
                detail = ", ".join(f"{t}({len(pubs[t])})" for t in multi[:4])
                if len(multi) > 4:
                    detail += " …"
                _set(ttable, f"{text}；⚠ 多源 {len(multi)} 个：{detail}", COL_ERR)
            else:
                _set(ttable, text, COL_OK if n_ok else MUTED)

    # 进程 / 可视化 / 数据源缺口（原先由已删除的 refresh_status 写入）
    if UI.get("proc_nodes"):
        loc_up, map_up = _slam_running()
        if loc_up and map_up:
            _set(UI["proc_nodes"], "定位 ✓ / 建图 ✓（互斥冲突!）", COL_ERR)
        elif loc_up:
            _set(UI["proc_nodes"], "定位 ✓ / 建图 ×", COL_OK)
        elif map_up:
            _set(UI["proc_nodes"], "定位 × / 建图 ✓", COL_OK)
        else:
            _set(UI["proc_nodes"], "定位 × / 建图 ×", COL_IDLE)
    if UI.get("proc_procs"):
        _set(UI["proc_procs"], PROCS.status_text())
    if UI.get("viz_rviz_status") is not None:
        rv = PROCS.running("rviz")
        _set(UI["viz_rviz_status"], f"RViz: {'运行中' if rv else '未运行'}",
             COL_OK if rv else COL_IDLE)
    if UI.get("viz_bridge_status") is not None:
        br = PROCS.running("foxglove")
        _set(UI["viz_bridge_status"], f"Bridge: {'运行中' if br else '未运行'}",
             COL_OK if br else COL_IDLE)
    if UI.get("ds_table") is not None and not hasattr(UI["ds_table"], "rows") and pubs:
        required = required_census_topics(active_backend(), effective_session_mode())
        missing = [t for t in required if not pubs.get(t)]
        multi = [t for t in CENSUS_TOPICS if len(pubs.get(t, [])) > 1
                 and t not in ("/tf", "/tf_static")]
        text = f"无发布者 {len(missing)}/{len(required)}"
        if missing:
            text += "：" + ", ".join(missing[:4]) + (" …" if len(missing) > 4 else "")
        if multi:
            text += "；⚠ 多源: " + ", ".join(multi[:4]) + (" …" if len(multi) > 4 else "")
        # Only missing publishers expected in this session warrant a warning.
        _set(UI["ds_table"], text,
             COL_ERR if multi else (COL_WARN if missing else COL_OK))

def _pan_2d(dx_frac: float, dy_frac: float) -> None:
    if not UI.available:
        return
    try:
        size_m = float(UI["range"].value or 40.0)
    except (TypeError, ValueError):
        size_m = 40.0
    dx, dy = _GRID_CACHE.get("pan_offset", (0.0, 0.0))
    _GRID_CACHE["pan_offset"] = (dx + dx_frac * size_m, dy + dy_frac * size_m)
    draw_grid(force=True)

def _reset_pan_2d() -> None:
    if not UI.available:
        return
    _GRID_CACHE["pan_offset"] = (0.0, 0.0)
    draw_grid(force=True)

def _zoom_2d(scale: float) -> None:
    if not UI.available or not UI.get("range"):
        return
    try:
        cur = float(UI["range"].value or 40.0)
    except (TypeError, ValueError):
        cur = 40.0
    _set_view_range(max(5.0, min(200.0, round(cur * scale))))

def fit_full_map() -> None:
    """Fit the display range to the loaded map extents, not an arbitrary crop."""
    if UI.available:
        _GRID_CACHE["pan_offset"] = (0.0, 0.0)
    with STATE.lock:
        candidates = [getattr(STATE, "cloud_pts", None),
                      getattr(STATE, "nav_fused_pts", None),
                      getattr(STATE, "loc_pts", None)]
    for pts in candidates:
        if pts is not None and len(pts):
            xy = pts[:, :2]
            span = max(float(xy[:, 0].max() - xy[:, 0].min()),
                       float(xy[:, 1].max() - xy[:, 1].min())) + 2.0
            _set_view_range(max(5.0, min(200.0, span)))
            return
    notify_user("暂无可拟合的地图点云", type="warning")

def drain_ui_events() -> None:
    """把工作线程/服务回调的事件搬到 UI 线程执行。"""
    with STATE.lock:
        events = STATE.motion_feedback.watchdog(time.monotonic())
    publish_motion_events(events)
    while True:
        try:
            event = STATE.motion_events.get_nowait()
        except queue.Empty:
            break
        if event['notify'] and event.get('terminal'):
            notify_user(event['text'], type={'ok': 'positive', 'err': 'negative',
                      'warn': 'warning'}.get(event['level'], 'info'),
                      timeout=0, close_button=True)
    while True:
        try:
            text = UI_EVENTS.get_nowait()
        except queue.Empty:
            break
        if UI.get("svc_result"):
            UI["svc_result"].set_text(text)
        elif UI.get("ip_result"):
            UI["ip_result"].set_text(text)

def drain_logs() -> None:
    if not UI.available:return
    deduplicator = globals().get('_GUI_LOG_DEDUP')
    queue_line = globals().get('_queue_log_line')
    if deduplicator is not None and queue_line is not None:
        for sev, text in deduplicator.flush():
            queue_line(sev, text)
    lines = []
    for _ in range(80):
        try:
            lines.append(STATE.log_q.get_nowait())
        except queue.Empty:
            break
    if lines and UI.get("log"):
        for line in lines:
            UI['log'].push(line)
    drain_ui_events()

# ---------------------------------------------------------------------------
# 页面
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# Single-page console: projected occupancy grid + manual SLAM/nav control
# ---------------------------------------------------------------------------
_GRID_VIEW = ViewCache(UI,'grid_view')
_GRID_CACHE = ViewCache(UI,'grid_cache',{'key':None})
_MAP_INTERACTION = ViewCache(UI, "map_interaction", {"mode": None})

def _update_interaction_buttons() -> None:
    mode = _MAP_INTERACTION.get('mode')
    for key, button_mode in (('set_initialpose_mode', 'initialpose'),
                             ('set_initialpose_direct', 'initialpose'),
                             ('set_goal_mode', 'nav_goal'),
                             ('set_route_mode', 'route_point')):
        try:
            button = UI.get(key)
            if button is None:
                continue
            active = mode == button_mode
            button.props(remove='outline color=primary color=secondary',
                         add=('color=primary' if active else 'outline'))
            button.update()
        except (AttributeError, KeyError, RuntimeError, asyncio.CancelledError):
            pass

def _set_map_interaction(mode: str | None) -> None:
    _MAP_INTERACTION['mode'] = mode
    _update_interaction_buttons()

def toggle_map_interaction(mode: str) -> bool:
    """Toggle map picking for a pose, single goal or series of route stations."""
    if mode not in ('initialpose', 'nav_goal', 'route_point'):
        raise ValueError(f'未知地图交互模式：{mode}')
    navigation_mode = UI.get("navigation_mode")
    if mode == "nav_goal" and navigation_mode is not None and navigation_mode.value != "地图选点移动":
        notify_user("请在导航页将任务模式切换为地图选点移动", type="warning")
        return False
    if mode == 'route_point' and (navigation_mode is None or navigation_mode.value != '地图巡航路线'
            or not TEACH_SESSION.active or TEACH_SESSION.source != 'map'):
        notify_user('请先新建地图巡航路线', type='warning')
        return False
    if _MAP_INTERACTION.get('mode') == mode:
        _set_map_interaction(None)
        notify_user("已取消本页地图选点", type="info")
        return False
    layout = UI.get("view_layout")
    if layout is not None and layout.value == "3D":
        with ui_sync_guard("view-layout") as entered:
            if entered:
                layout.value = "2D"
    _set_map_interaction(mode)
    if mode == 'route_point':
        notify_user('连续点击 2D 地图添加站点，再次点击按钮结束选点', type='info')
        return True
    label = '初始位姿' if mode == 'initialpose' else '目标点'
    notify_user(f'请在 2D 地图上点击设置{label}；再次点击按钮可取消', type='info')
    return True

def cancel_active_interaction(*, notify: bool = True) -> bool:
    """Cancel map-click selection and any goal still waiting for a plan."""
    mode = _MAP_INTERACTION.get('mode')
    with STATE.lock:
        pending = bool(STATE.pending_goal is not None or STATE.plan_pending
                       or STATE.global_pending)
        if pending:
            STATE.goal_seq += 1
            STATE.pending_goal = None
            STATE.clear_task_display()
    _set_map_interaction(None)
    if pending and UI.get('goal_result'):
        UI['goal_result'].set_text('已取消等待中的导航目标，可重新选点')
    changed = mode is not None or pending
    if notify:
        label = {'initialpose': '设置初始位姿', 'nav_goal': '设置目标点'}.get(
            mode, '当前操作')
        notify_user(f'已取消{label}' if changed else '当前没有待取消的地图操作',
                    type='info')
    if changed:
        push_log('info', '已取消地图交互' + ('及等待中的导航目标' if pending else ''))
    try:
        draw_grid(force=True)
    except (RuntimeError, asyncio.CancelledError):
        pass
    return changed

async def cancel_navigation_goal() -> bool:
    """Cancel active execution or pending planning without false error alerts."""
    with STATE.lock:
        has_goal = bool(STATE.pending_goal is not None or STATE.plan_pending
                        or STATE.global_pending or STATE.goal_target is not None)
    active = bool(PROCS.running('execution') or TASK_STATE.active
                  or TASK_STATE.context is not None)
    if active:
        await stop_navigation_motion()
        _set_map_interaction(None)
        return True
    if has_goal:
        with STATE.lock:
            STATE.goal_seq += 1
            STATE.pending_goal = None
            STATE.clear_task_display()
        if UI.get('goal_result'):
            UI['goal_result'].set_text('导航目标已取消，可重新选点')
        _set_map_interaction(None)
        draw_grid(force=True)
        notify_user('导航目标已取消', type='info')
        push_log('info', '导航目标已取消')
        return True
    _set_map_interaction(None)
    if UI.get('goal_result'):
        UI['goal_result'].set_text('当前没有活动或等待中的导航目标')
    notify_user('当前没有活动导航目标', type='info')
    return False

def _card2(title: str):
    card = ui.card().classes("w-full p-3 gap-2 compact-card")
    with card:
        with ui.row().classes("items-center gap-2"):
            ui.element("span").classes("section-pill")
            _lbl(title, "text-sm font-semibold text-slate-100 tracking-wide")
    return card

def _mapping_static_points(points):
    return map_pipeline._mapping_static_points(points, _grid_ground())

_MAP_LAYER_CACHE = {}

def _grid_source():
    missed_enabled = bool(UI.get('missed_on') and UI['missed_on'].value)
    cache = globals().get('_MAP_LAYER_CACHE')
    if cache is None:
        cache = {}

    def cached_layer(name, key, build):
        entry = cache.get(name)
        if entry is None or entry[0] != key:
            entry = cache[name] = (key, build())
        return entry[1]

    requested=str(UI['src'].value) if UI.get('src') else '自动'
    body_age=STATE.age_of('body_pose')
    live_scan_age=STATE.age_of('bridge_cloud')
    live_scan_active=live_scan_age is not None and live_scan_age<=1.0
    with STATE.lock:
        loc,cloud=STATE.loc_pts,STATE.cloud_pts
        nav_static,nav_dyn=STATE.nav_fused_pts,STATE.nav_dyn_pts
        live=getattr(STATE,'live_pts',None)
        seq=(STATE.loc_seq,STATE.cloud_seq,STATE.nav_map_seq,getattr(STATE,'live_seq',0))
        ref_grid=getattr(STATE,'ref_grid',None);live_grid=getattr(STATE,'live_grid',None)
        grid_seq=getattr(STATE,'grid_seq',0)
        pose=STATE.pose;pose_z=STATE.pose_z;trail=list(STATE.trail)
        if body_age is not None and body_age<.5:
            pose=getattr(STATE,'control_pose',pose)
            body=getattr(STATE,'body_pose_xyz',None)
            if body is not None:pose_z=body[2]
        selector = globals().get('_select_scan_synchronized_pose')
        if selector is not None:
            pose, scan_skew_ms = selector(
                pose, None, getattr(STATE, 'scan_body_pose', None),
                getattr(STATE, 'scan_stamp_ns', 0),
                getattr(STATE, 'scan_body_stamp_ns', 0), live_scan_active)
            STATE.scan_pose_skew_ms = scan_skew_ms
        task_phase=str(getattr(getattr(STATE,'navigation_task',None),'phase','IDLE'))
        planner_running = any(row.get('name') == '/scan_planner_node' and row.get('count', 0) > 0
                              for row in getattr(STATE, 'node_rows', ()))
    if not live_scan_active:live=None
    scan=scan_freshness(getattr(STATE,'nav_scan_stamp_ns',0),time.time())
    now_mono=time.monotonic()
    detailed=bool(UI.get('render') and UI['render'].value in ('原始点云', '细节点云'))
    def fresh(key, limit=2.):
        a=STATE.age_of(key)
        return a is not None and a<limit
    # Liveness must follow data, not only process ownership: SLAM may be started
    # from a terminal, and a GUI-owned process can exist with no map data.
    nav_live=scan['scan_ready'] and fresh('nav_dynamic',3.)
    mode = effective_session_mode()
    localization_locked = mode == 'localization'
    mapping_live = mode == 'mapping' or (not mode and fresh('cloud_map'))
    loc_live = localization_locked or fresh('loc_map')
    # An observed empty room (0) is valid; an entirely unknown (-1) grid is not.
    def grid_has_data(layer):
        return (layer is not None and now_mono-layer[4]<4. and bool(np.any(layer[0]>=0)))
    nav_grid_ready=grid_has_data(ref_grid) or grid_has_data(live_grid)
    if requested in ('导航','占据栅格'):
        source='导航栅格'
    elif requested=='诊断':
        source='诊断'
    elif requested=='建图':
        source='建图'
    elif requested=='定位':
        source='定位地图'
    else:
        nav_task_active = bool(
            PROCS.running('execution') or task_phase not in
            ('IDLE', 'ARRIVED', 'FAILED', 'CANCELLED'))
        if nav_task_active or planner_running:
            # During a navigation task the operator's visual context must not
            # flip to mapping/localization because one nav frame is briefly
            # stale. Keep the navigation view and show its own waiting state.
            source='导航栅格'
        else:
            source=choose_map('自动',nav_live,mapping_live,loc_live,
                              localization_locked=localization_locked)
            if source=='等待':
                if nav_live:source='导航栅格'
                elif fresh('cloud_map'):source='建图'
                elif fresh('loc_map'):source='定位地图'
            # A live process does not imply live data: after the ROS worker dies the
            # desk keeps running while every topic stops. Never present a stale map
            # as current.
            if not localization_locked and not (nav_live or
                    fresh('cloud_map',3.) or fresh('loc_map',3.) or fresh('bridge_cloud',3.)):
                source='等待'
    def stack(parts):
        parts=[x for x in parts if x is not None and len(x)]
        return np.vstack(parts) if parts else None
    # Low-cost raster colours differ per content type; the live layer stays cyan.
    ref_color,live_color={'导航栅格':((190,150,255),(79,239,219)),
                          '诊断':((190,150,255),(79,239,219)),
                          '建图':((190,150,255),(79,239,219)),
                          '定位地图':((196,181,253),(79,239,219))}.get(
                              source,((190,150,255),(79,239,219)))
    style=None if detailed else (ref_color,live_color,True)
    _GRID_BASE_PTS['pts']=None
    _GRID_BASE_PTS['window']=None
    _GRID_BASE_PTS['missed_xy']=None
    _GRID_BASE_PTS['mode']=source
    # Occupancy PGM is the display base for navigation/localization; mapping
    # keeps its live floor/obstacle view. Detailed point views keep raw clouds.
    if source in ('导航栅格', '诊断', '定位地图') and not detailed:
        _loader = globals().get('_load_occupancy_base')
        _GRID_BASE_PTS['base_grid'], _GRID_BASE_PTS['base_boundary'] = (
            _loader() if _loader is not None else (None, None))
    else:
        _GRID_BASE_PTS['base_grid']=None
        _GRID_BASE_PTS['base_boundary']=None
    with STATE.lock:
        _GRID_BASE_PTS['global']=getattr(STATE,'global_grid',None) if source in ('导航栅格','诊断') else None
        search=getattr(STATE,'search_grid',None)
        _GRID_BASE_PTS['search']=search if source in ('导航栅格','诊断') and search is not None and now_mono-search[4]<3. else None
    grids=None
    if source=='导航栅格':
        if detailed:
            points=stack([nav_static,nav_dyn]);dynamic=nav_dyn;grids=None
            detail='导航 · 原始点云（高性能点云投影）'
        elif nav_grid_ready:
            points=None;dynamic=None;grids=(ref_grid,live_grid)
            detail='导航 · 紫=静态 / 青=实时 / 橙=膨胀边界 / 白=可达'
            if _GRID_BASE_PTS['search'] is None:
                detail += (' · 全局预检快照已过期' if search is not None
                           else ' · 等待全局预检栅格')
        else:
            # Low-cost mode must never fall back to point clouds: that is the
            # high-performance path and it is what made the GUI heavy.
            points=None;dynamic=None
            background=_GRID_BASE_PTS.get('global')
            grids=(background,None) if background is not None else None
            detail='导航 · 全局背景，等待局部栅格'
        if not scan['scan_ready']:
            detail += (' · 等待原始扫描（当前为历史缓存）' if scan['scan_age_s'] is None else
                       f" · 原始扫描已过期 {scan['scan_age_s']:.1f}s（当前为历史缓存）")
    elif source=='诊断':
        # Diagnostic view: one canvas for all planning layers. It is still a
        # 2D planning projection, not raw 3D; raw cloud counts stay in the
        # status panel so they cannot be confused with occupancy.
        if detailed:
            points=stack([loc,cloud,nav_static,nav_dyn]);dynamic=nav_dyn;grids=None
            detail='诊断 · 点云叠加（定位+建图+静态+实时）'
        else:
            points=None;dynamic=None
            background=_GRID_BASE_PTS.get('global')
            grids=(ref_grid,live_grid) if nav_grid_ready else ((background,None) if background is not None else None)
            detail='诊断 · 紫=静态 / 青=实时 / 橙=膨胀边界 / 白=可达'
            if _GRID_BASE_PTS.get('search') is None:
                detail += ' · 等待 search 可达层'
    elif source=='建图':
        if detailed:
            pts=stack([cloud,live]);points=pts;grids=None;dynamic=live
            detail='建图 · 原始点云（高性能点云投影）'
        else:
            # Same static-only semantics as navigation; no live layer here.
            layer = cached_layer('obstacles', (seq[1], round(_grid_ground(), 3)),
                                 lambda: _points_to_grid_layer(_mapping_static_points(cloud))
                                 if cloud is not None else None)
            with STATE.lock:
                floor_key = (getattr(STATE, 'mapping_floor_seq', 0), len(STATE.mapping_floor_cells))
                entry = cache.get('floor')
                if entry is None or entry[0] != floor_key:
                    floor_cells = list(STATE.mapping_floor_cells)
            if entry is None or entry[0] != floor_key:
                floor_layer = None
                if floor_cells:
                    floor = np.asarray(floor_cells, dtype=float)
                    floor_layer = _points_to_grid_layer((floor + .5) * .1)
                    if floor_layer is not None:
                        floor_layer[0][floor_layer[0] == 100] = 0
                entry = cache['floor'] = (floor_key, floor_layer)
            floor_layer = entry[1]
            points=None;grids=(layer,floor_layer) if layer is not None or floor_layer is not None else None;dynamic=None
            _hole_fn = globals().get('detect_mapping_blind_holes')
            if missed_enabled and _hole_fn:
                _GRID_BASE_PTS['missed_xy'] = _hole_fn(layer, floor_layer, pose)
            detail='建图 · 白=已扫地面 / 灰紫=障碍 / 橙=漏扫盲区 / 紫圈=15m雷达'
    elif source=='定位地图':
        if not detailed or missed_enabled:
            ref_layer = cached_layer('prior', seq[0], lambda: _points_to_grid_layer(loc)) if loc is not None else None
            live_layer = cached_layer('live', seq[3], lambda: _points_to_grid_layer(live)) if live is not None else None
            _miss_fn = globals().get('detect_localization_missed')
            if missed_enabled and _miss_fn:
                _GRID_BASE_PTS['missed_xy'] = _miss_fn(ref_layer, live_layer, pose)[0]
        if detailed:
            pts=stack([loc,live])
            points=pts;grids=None;dynamic=live;detail='定位 · 原始点云（紫=先验 / 青=实时 / 橙=漏检盲区）'
        else:
            points=None;grids=(ref_layer,live_layer) if (ref_layer is not None or live_layer is not None) else None
            dynamic=None;detail='定位 · 紫=先验地图 / 青=实时激光 / 橙=漏检盲区'
    else:
        _GRID_BASE_PTS['missed_xy'] = None
        points=None;dynamic=None
        err=str(getattr(STATE,'ros_error','') or '')
        detail=('ROS 数据已停止：'+err[:60]) if err else '等待模块启动或数据刷新' 
    now_diag=time.monotonic()
    try:
        worker_txt='ok' if WORKER.connected.is_set() else 'down'
    except Exception:  # noqa: BLE001
        worker_txt='?'
    # Detailed counters are opt-in. Normal GUI use logs only source transitions.
    diag_enabled=os.environ.get('N01_GUI_MAP_DIAGNOSTICS','0')=='1'
    if diag_enabled and now_diag-_GRID_DIAG.get('t',0.)>30.:
        _GRID_DIAG['t']=now_diag
        push_log('info', "地图诊断 "
                         f"src={source} pts={0 if points is None else len(points)} "
                         f"dyn={0 if dynamic is None else len(dynamic)} "
                         f"nav_static={0 if nav_static is None else len(nav_static)} "
                         f"nav_dyn={0 if nav_dyn is None else len(nav_dyn)} "
                         f"cloud={0 if cloud is None else len(cloud)} "
                         f"loc={0 if loc is None else len(loc)} "
                         f"grid_ref={0 if ref_grid is None else int((ref_grid[0]==100).sum())} "
                         f"grid_live={0 if live_grid is None else int((live_grid[0]==100).sum())} "
                         f"pose={'yes' if pose is not None else 'no'} "
                         f"dyn_age={STATE.age_of('nav_dynamic') if STATE.age_of('nav_dynamic') is not None else -1:.2f}s "
                         f"cloud_age={STATE.age_of('bridge_cloud') if STATE.age_of('bridge_cloud') is not None else -1:.2f}s "
                         f"worker={worker_txt}")
    if _GRID_BASE_PTS.get('base_grid') is not None:
        detail += ' · PGM底图'
    if (not diag_enabled and _GRID_DIAG.get('source')!=source
            and now_diag-_GRID_DIAG.get('source_log_t',float('-inf'))>=5.):
        _GRID_DIAG['source']=source
        _GRID_DIAG['source_log_t']=now_diag
        push_log('info',f'地图显示切换：{detail}')
    return points,detail,(*seq,source,live is not None,grid_seq,detailed,_GRID_BASE_PTS.get('search') is not None),dynamic,pose,pose_z,trail,grids,style

def _grid_ground():
    with STATE.lock:
        fitted=STATE.ground_model
    if fitted is not None:
        return float(fitted[0].height(*fitted[1]))
    try:
        value = float(UI["ground_z"].value) if UI.get("ground_z") else DEFAULT_NAV_GROUND
    except (TypeError, ValueError):
        value = DEFAULT_NAV_GROUND
    return value if math.isfinite(value) else DEFAULT_NAV_GROUND

def _selected_pcd_path():
    """Return the PCD whose same-stem occupancy base should be displayed."""
    for key in ('nav_pcd', 'map_path'):
        w = UI.get(key)
        if w is None:
            continue
        try:
            text = str(w.value or '').strip()
        except Exception:
            continue
        if text.lower().endswith('.pcd'):
            return text
    with STATE.lock:
        text = str(STATE.loc.get('map_path', '') or '')
    return text if text.lower().endswith('.pcd') else ''

def _load_occupancy_base():
    """Load map_server PGM/JSON for display. Never used by localization math."""
    return load_occupancy_base_for_pcd(_selected_pcd_path())

async def draw_3d(force: bool = False) -> None:
    if not UI.available or UI["view_layout"].value == "2D":
        return
    cache = UI.view().caches
    if cache.get("map_3d_busy"):
        return
    now = time.monotonic()
    if not force and now - cache.get("map_3d_last_s", -math.inf) < 0.7:
        return
    # Avoid copying clouds, trails, joints, and paths when no 3D input changed.
    # Freshness booleans are included so a stopped live stream still disappears.
    body_age_for_gate, scan_age_for_gate = STATE.age_of("body_pose"), STATE.age_of("bridge_cloud")
    body_fresh = body_age_for_gate is not None and body_age_for_gate < 0.5
    scan_fresh = scan_age_for_gate is not None and scan_age_for_gate <= 1.0
    ui_map_key = ""
    if UI.get("map_path"):
        ui_map_key = str(UI["map_path"].value or "").strip()
    if not ui_map_key and UI.get("nav_pcd"):
        ui_map_key = str(UI["nav_pcd"].value or "").strip()
    if ui_map_key.casefold() in {"", "(空)", "—", "-", "none"}:
        ui_map_key = ""
    with STATE.lock:
        fitted_for_signature = STATE.ground_model
        plane_signature = (None if fitted_for_signature is None else tuple(
            round(float(getattr(fitted_for_signature[0], name)), 4)
            for name in ('a', 'b', 'c')))
        change_signature = (
            STATE.loc_seq, STATE.cloud_seq, STATE.live_seq, STATE.pose_revision,
            getattr(STATE, "control_pose_revision", 0), getattr(STATE, "projection_seq", 0),
            STATE.global_seq, STATE.plan_seq, STATE.goal_seq,
            STATE.mapping.get("session"), len(STATE.mapping_floor_cells),
            body_fresh, scan_fresh,
            plane_signature,
        )
    change_signature += (
        UI["src"].value, UI["view_layout"].value,
        bool(UI.get("missed_on") and UI["missed_on"].value),
        bool(UI.get("lidar_ring_on") and UI["lidar_ring_on"].value),
        bool(UI.get("raw_3d_on") and UI["raw_3d_on"].value),
        bool(UI.get("trail_on") and UI["trail_on"].value),
        bool(UI.get("urdf_3d_on") and UI["urdf_3d_on"].value),
        bool(UI.get("chase_3d_on") and UI["chase_3d_on"].value),
        id(_GRID_BASE_PTS.get("global")), id(_GRID_BASE_PTS.get("base_grid")),
        id(_GRID_BASE_PTS.get("missed_xy")), round(_grid_ground(), 4), ui_map_key,
    )
    if not force and change_signature == cache.get("map_3d_change_signature"):
        return
    cache["map_3d_busy"] = True
    try:
        body_age, scan_age = STATE.age_of("body_pose"), STATE.age_of("bridge_cloud")
        in_mapping = (
            UI["src"].value == "建图"
            or (UI["src"].value == "自动" and effective_session_mode() == "mapping")
        )
        floor_cells = None
        fitted_ground = None
        urdf_xml = None
        joints = {}
        tilt = (0.0, 0.0)
        with STATE.lock:
            static = STATE.loc_pts
            static_seq = STATE.loc_seq
            if static is None or not len(static) or in_mapping:
                static = STATE.cloud_pts
                static_seq = STATE.cloud_seq
            live = STATE.live_pts if scan_age is not None and scan_age <= 1.0 else None
            live_seq = STATE.live_seq
            pose = STATE.pose
            if body_age is not None and body_age < 0.5:
                pose = getattr(STATE, "control_pose", None) or pose
            selector = globals().get("_select_scan_synchronized_pose")
            if selector is not None:
                pose, scan_skew_ms = selector(
                    pose, None, getattr(STATE, "scan_body_pose", None),
                    getattr(STATE, "scan_stamp_ns", 0),
                    getattr(STATE, "scan_body_stamp_ns", 0), scan_fresh)
                STATE.scan_pose_skew_ms = scan_skew_ms
            paths = STATE.global_xy.copy(), STATE.plan_xy.copy()
            global_seq, plan_seq = STATE.global_seq, STATE.plan_seq
            trail = list(STATE.trail)
            goal = STATE.goal_target
            goal_seq = STATE.goal_seq
            if in_mapping and STATE.mapping_floor_cells:
                floor_cells = np.asarray(list(STATE.mapping_floor_cells), dtype=float).reshape(-1, 2)
            urdf_xml = getattr(STATE, "robot_description_xml", None)
            joints = dict(STATE.projection_joints)
            tilt = STATE.body_tilt
            fitted_ground = STATE.ground_model
            loaded_map_key = str(STATE.loc.get("map_path", "") or "").strip()
            if loaded_map_key.casefold() in {"", "(空)", "—", "-", "none"}:
                loaded_map_key = ""
            if not in_mapping and not loaded_map_key:
                loaded_map_key = ui_map_key
        missed_on = bool(UI.get("missed_on") and UI["missed_on"].value)
        lidar_ring_on = bool(UI.get("lidar_ring_on") and UI["lidar_ring_on"].value)
        raw_3d_on = bool(UI.get("raw_3d_on") and UI["raw_3d_on"].value)
        urdf_3d_on = bool(UI.get("urdf_3d_on") and UI["urdf_3d_on"].value)
        if urdf_3d_on and not (isinstance(urdf_xml, str) and urdf_xml.strip()):
            try:
                cached_urdf = (Path(SCENE3D_CACHE_DIR) / _ROBOT_DESCRIPTION_CACHE_NAME).read_text(
                    encoding="utf-8")
            except OSError:
                cached_urdf = ""
            if cached_urdf.strip():
                urdf_xml = cached_urdf
        chase_3d_on = bool(UI["chase_3d_on"].value) if UI.get("chase_3d_on") else True
        missed_xy = _GRID_BASE_PTS.get("missed_xy")
        occ_grid = None if in_mapping else (_GRID_BASE_PTS.get("global") or _GRID_BASE_PTS.get("base_grid"))
        floor_grid = None
        if floor_cells is not None and len(floor_cells):
            fl = _points_to_grid_layer((floor_cells + 0.5) * 0.1)
            if fl is not None:
                fl[0][fl[0] == 100] = 0
                floor_grid = fl
        ground_z = _grid_ground()
        if fitted_ground is not None:
            plane = fitted_ground[0]
            ground_plane = (float(plane.a), float(plane.b), float(plane.c))
        else:
            ground_plane = (0.0, 0.0, float(ground_z))
        plane_bucket = tuple(round(round(value / 0.05) * 0.05, 10)
                             for value in ground_plane)
        mapping_rebuild = False
        if occ_grid is not None:
            grid_stamp = occ_grid[4] if isinstance(occ_grid, (tuple, list)) and len(occ_grid) > 4 else None
            grid_data = occ_grid[0] if isinstance(occ_grid, (tuple, list)) else occ_grid
            grid_shape = tuple(np.shape(grid_data))
            static_map_rev = (("loaded_grid", loaded_map_key, plane_bucket) if loaded_map_key else
                              ("grid", id(grid_data), grid_stamp, grid_shape, plane_bucket))
        elif in_mapping:
            point_cell_count = ((0 if static is None else int(len(static)))
                                + (0 if floor_cells is None else int(len(floor_cells))))
            static_map_rev, mapping_rebuild = _mapping_3d_revision(
                cache, now, point_cell_count, plane_bucket, force=force)
        else:
            # A loaded localization map is immutable for this view: compile it
            # once, not on every /localization_map heartbeat.
            static_len = int(len(static)) if static is not None else 0
            static_map_rev = (("loaded_cloud", loaded_map_key, plane_bucket) if loaded_map_key else
                              ("loc_cloud", static_len, plane_bucket))
        trail_seq = (tuple(trail), round(ground_z, 4))
        snapshot = {
            "static_map_rev": static_map_rev, "static_xyz": static,
            "urdf_xml": urdf_xml, "urdf_3d_on": urdf_3d_on,
            "pose": pose, "joints": joints, "tilt": tilt,
            "live_pts": live, "live_seq": live_seq,
            "global_xy": paths[0], "global_seq": global_seq,
            "plan_xy": paths[1], "plan_seq": plan_seq,
            "trail": trail, "trail_seq": trail_seq,
            "goal": goal, "goal_seq": (goal_seq, goal),
            "ground_z": ground_z, "occ_grid": occ_grid, "floor_grid": floor_grid,
            "ground_plane": ground_plane,
            "missed_xy": missed_xy, "missed_on": missed_on,
            "lidar_ring_on": lidar_ring_on, "raw_3d_on": raw_3d_on,
            "trail_on": bool(UI.get("trail_on") and UI["trail_on"].value),
            "chase_on": chase_3d_on,
        }
        controller = cache.get("scene_3d")
        if controller is None:
            return
        await controller.sync(snapshot)
        if in_mapping and mapping_rebuild:
            cache["map_3d_mapping_revision"] = static_map_rev
            cache["map_3d_mapping_count"] = point_cell_count
            cache["map_3d_mapping_compile_s"] = now
            cache["map_3d_mapping_generation"] = static_map_rev[1]
        if not UI.available or UI["view_layout"].value == "2D":
            return
        cache["map_3d_last_s"] = time.monotonic()
        cache["map_3d_change_signature"] = change_signature
    except Exception as exc:  # noqa: BLE001
        push_log("warn", f"3D 视图刷新异常：{exc}")
    finally:
        cache["map_3d_busy"] = False

def tick_3d_pose() -> None:
    """Update only the live robot transform; never touch static scene assets."""
    if not UI.available or UI["view_layout"].value == "2D":
        return
    cache = UI.view().caches
    if cache.get("map_3d_busy") or cache.get("pose_3d_busy"):
        return
    controller = cache.get("scene_3d")
    if controller is None:
        return
    body_age = STATE.age_of("body_pose")
    scan_age = STATE.age_of("bridge_cloud")
    scan_active = scan_age is not None and scan_age <= 1.0
    with STATE.lock:
        pose = STATE.pose
        if body_age is not None and body_age < 0.5:
            pose = getattr(STATE, "control_pose", None) or pose
        selector = globals().get("_select_scan_synchronized_pose")
        if selector is not None:
            pose, scan_skew_ms = selector(
                pose, None, getattr(STATE, "scan_body_pose", None),
                getattr(STATE, "scan_stamp_ns", 0),
                getattr(STATE, "scan_body_stamp_ns", 0), scan_active)
            STATE.scan_pose_skew_ms = scan_skew_ms
        joints = dict(STATE.projection_joints)
        tilt = tuple(STATE.body_tilt)
        revision = (
            STATE.pose_revision, getattr(STATE, "control_pose_revision", 0),
            getattr(STATE, "projection_seq", 0), body_age is not None and body_age < 0.5,
            getattr(STATE, "scan_body_stamp_ns", 0), scan_active,
        )
    ground_z = _grid_ground()
    signature = (revision, pose, tuple(sorted(joints.items())), tilt, ground_z)
    if signature == cache.get("pose_3d_signature"):
        return
    cache["pose_3d_busy"] = True
    try:
        controller.sync_pose_and_joints(pose, joints, tilt, ground_z)
        cache["pose_3d_signature"] = signature
    except Exception as exc:  # noqa: BLE001
        push_log("warn", f"3D 位姿刷新异常：{exc}")
    finally:
        cache["pose_3d_busy"] = False

def draw_grid(force: bool = False) -> None:
    if not UI.available:
        return
    cache = UI.view().caches
    cache['grid_force'] = cache.get('grid_force', False) or force
    task = cache.get('grid_task')
    if task is None or task.done():
        task = asyncio.create_task(_draw_grid_pending())
        cache['grid_task'] = task
        UI.view().tasks.add(task)
        task.add_done_callback(UI.view().tasks.discard)

async def _draw_grid_pending() -> None:
    cache = UI.view().caches
    force = cache.pop('grid_force', False)
    try:
        last = float(cache.get('grid_last_s', 0.0))
        interval = _GRID_MIN_INTERVAL_S
        wait = max(0.0, interval - (time.monotonic() - last))
        if wait > 0:
            await asyncio.sleep(wait)
        cache['grid_last_s'] = time.monotonic()
        await _draw_grid_async(force)
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        try:
            _line = traceback.extract_tb(exc.__traceback__)[-1]
            _where = f'{_line.filename.rsplit("/",1)[-1]}:{_line.lineno}'
        except Exception:  # noqa: BLE001
            _where = '?'
        push_log('warn', f'地图刷新失败：{exc} @ {_where}')
        if UI.get('grid_info'):
            UI['grid_info'].set_text(f'地图刷新失败：{exc}')

async def _draw_grid_async(force: bool = False) -> None:
    if not UI.get("map_image"):
        return
    points, label, seq, dynamic_points, pose, _pose_z, trail, grids, style = _grid_source()
    if not force and UI.get('view_layout') and UI['view_layout'].value == '3D':
        return
    try:
        visible_extent = max(5.0, min(200.0, float(UI["range"].value)))
    except (KeyError, TypeError, ValueError):
        visible_extent = 100.0
    scale_kwargs = {}
    if grids:
        layer = next((item for item in grids if item is not None), None)
        if layer is not None and len(layer) >= 4:
            scale_kwargs = dict(grid_width=layer[0].shape[1], grid_height=layer[0].shape[0],
                                grid_resolution_m=layer[3])
    if UI.get("grid_scale_info"):
        UI["grid_scale_info"].set_text(
            format_2d_scale_info(GRID_IMAGE_PX, visible_extent, **scale_kwargs))
    if not grids and (points is None or len(points) == 0) and pose is None:
        msg=f"{label}：没有位姿也没有地图数据（导航/建图/定位都未就绪）"
        if UI.get("grid_info"):
            UI["grid_info"].set_text(msg)
        placeholder=_placeholder_png("NO DATA\n" + msg)
        UI["map_image"].set_source(placeholder)
        _GRID_VIEW.clear()
        if UI.get('navigation_mode') is not None:
            _update_route_overlay()
        _GRID_CACHE['image_source']=placeholder
        return
    with STATE.lock:
        plan_xy = list(STATE.plan_xy)
        plan_seq = STATE.plan_seq
        plan_active = STATE.plan_active
        goal_failed = STATE.goal_failed
        global_xy = list(STATE.global_xy)
        global_seq = STATE.global_seq
        global_active = STATE.global_active
        model=STATE.robot_projection;model_error=STATE.robot_projection_error
        joints=dict(STATE.projection_joints);times=dict(STATE.projection_joint_times)
        tilt=STATE.body_tilt
        inflated=STATE.nav_inflated_pts if (UI.get('inflate_on') and UI['inflate_on'].value) else None
        inflated_seq=STATE.nav_inflated_seq
        observed=STATE.nav_dyn_pts
        risk=None
        risk_seq=STATE.nav_risk_seq
        render_rev=getattr(STATE, 'render_rev', 0)
        failure=dict(STATE.feasibility.get('failure_context',{})) if STATE.feasibility.get('goal_id')==STATE.plan_goal_ns else {}
        envelope=dict(STATE.feasibility.get('planning_footprint',{}))
    if not envelope.get('vertices_m'):
        with STATE.lock:
            poly=list(getattr(STATE,'footprint_polygon',[]) or [])
        if poly:
            envelope={'vertices_m':poly,'model':'robot_footprint'}
    try:
        if UI.get('planning_model') and UI['planning_model'].value == 'double_cylinder':
            envelope = {'centers_x_m': [-0.18, 0.18], 'radius_m': 0.25,
                        'model': 'double_cylinder'}
    except Exception:  # noqa: BLE001
        pass
    now=time.monotonic()
    joints={k:v for k,v in joints.items() if now-times.get(k,0)<=.5}
    model_key=model_visual_key(model,joints,tilt)
    if _GRID_CACHE.get('model_key')!=model_key:
        model_polygons=[]
        if model is not None:
            try:model_polygons=await asyncio.to_thread(model.polygons,joints,tilt);model_error=''
            except ValueError as exc:model_error=str(exc)
        if not UI.available:return
        _GRID_CACHE['model_key']=model_key
        _GRID_CACHE['model_polygons']=model_polygons
        _GRID_CACHE['model_error']=model_error
    model_polygons=_GRID_CACHE.get('model_polygons',[])
    model_error=_GRID_CACHE.get('model_error',model_error)
    inflated_age=STATE.age_of('nav_inflated')
    if inflated_age is None or inflated_age>1.:inflated=None
    review_age=STATE.age_of('feasibility')
    if review_age is None or review_age>.75:envelope=None;failure={}
    blocked=None
    position=failure.get('position',[])
    if len(position)>=2 and all(isinstance(v,(int,float)) and math.isfinite(v)for v in position[:2]):
        blocked=(position[0],position[1],'#fbbf24'if failure.get('reason')=='footprint_coverage_missing'else'#f87171')
    # 发布者中途消失时，最后一条路径不能继续按“活动”着色。
    # 与 _chain_state / refresh_console 共用同一判据 _nav_paths_live()，
    # 避免“地图灰了导航页还绿”的三套定义漂移。
    nav_path_live, plan_path_live = _nav_paths_live()
    if not plan_path_live:
        plan_active = False
    # 全局参考独立显示；局部前段暂不可用时仍保留完整参考线。
    if not nav_path_live:
        global_active = False
    if not grids and (points is None or not len(points)):
        if _GRID_CACHE.get('image_source')!=_BLANK_PNG:
            UI["map_image"].set_source(_BLANK_PNG)
            _GRID_VIEW.clear()
            if UI.get('navigation_mode') is not None:
                _update_route_overlay()
            _GRID_CACHE['image_source']=_BLANK_PNG
        if UI.get("grid_info"):
            UI["grid_info"].set_text("等待当前模式的数据；可从右侧选择建图、定位或导航")
        return
    try:
        half = float(UI["range"].value) / 2.0
    except (TypeError, ValueError):
        half = 50.0
    half = max(2.5, min(100.0, half))
    size_m = 2.0 * half
    if pose is not None:
        center_x,center_y=pose[:2]
    elif grids:
        layer=next(g for g in grids if g is not None)
        center_x=layer[1]+layer[0].shape[1]*layer[3]/2
        center_y=layer[2]+layer[0].shape[0]*layer[3]/2
    else:
        center_x=float(np.median(points[:,0]));center_y=float(np.median(points[:,1]))
    pan_dx, pan_dy = _GRID_CACHE.get("pan_offset", (0.0, 0.0))
    center_x = float(center_x) + float(pan_dx)
    center_y = float(center_y) + float(pan_dy)
    view = {"x0": center_x - half, "y0": center_y - half, "size_m": size_m,
            "center": (center_x, center_y), "half": half}
    ground = _grid_ground()
    goal_xy = None
    try:
        if UI.get("goal_x") and UI.get("goal_y"):
            goal_xy = (float(UI["goal_x"].value), float(UI["goal_y"].value))
    except (TypeError, ValueError):
        goal_xy = None
    with STATE.lock:
        external_yaw = getattr(STATE, 'external_goal_yaw', None)
        if external_yaw is not None:
            goal_xy = STATE.goal_target
    trail_on = bool(UI["trail_on"].value) if UI.get("trail_on") else False
    missed_on = bool(UI["missed_on"].value) if UI.get("missed_on") else False
    lidar_ring_on = bool(UI["lidar_ring_on"].value) if UI.get("lidar_ring_on") else False
    key = (str(UI["src"].value), str(UI.get("render").value) if UI.get("render") else '',
           int(render_rev),
           round(float(UI["range"].value or 50), 1),
           round(float(pan_dx), 2), round(float(pan_dy), 2),
           round(ground, 3),
           seq, None if pose is None else tuple(round(v, 2) for v in pose),
           len(trail), goal_xy, plan_seq, plan_active, goal_failed,
           global_seq, global_active,risk_seq,blocked,model_key,model_error,inflated_seq,inflated is not None,bool(envelope),
           trail_on, missed_on, lidar_ring_on)
    if not force and key == _GRID_CACHE.get("key"):
        return
    # Treat an all-unknown grid as "no payload" as well: otherwise an empty
    # update replaces a valid previous frame with a blank one and the live
    # point-cloud/layer view appears to flicker.
    has_grid_payload = False
    if grids:
        for layer in grids:
            if layer is not None and len(layer) >= 1:
                data = layer[0]
                if data is not None and getattr(data, "size", 0) and np.any(data >= 0):
                    has_grid_payload = True
                    break
    has_payload = bool(points is not None and len(points)) or has_grid_payload
    if not has_payload:
        previous = _GRID_CACHE.get('image_source')
        if previous:
            if UI.get("grid_info"):
                UI["grid_info"].set_text(f"{label}：没有新帧，保持上一帧")
            return
        msg=f"{label}：当前数据源没有数据（话题未启动或未收到）"
        if UI.get("grid_info"):
            UI["grid_info"].set_text(msg)
        placeholder=_placeholder_png("NO DATA\n" + msg)
        UI["map_image"].set_source(placeholder)
        _GRID_VIEW.clear()
        if UI.get('navigation_mode') is not None:
            _update_route_overlay()
        _GRID_CACHE['image_source']=placeholder
        push_log('warn', msg)
        return
    arrow_yaw = None
    try:
        if UI.get("goal_yaw_on") and UI["goal_yaw_on"].value:
            goal_yaw = math.radians(float(UI["goal_yaw"].value))
            arrow_yaw = goal_yaw
        else:
            with STATE.lock:
                frozen = getattr(STATE, "goal_yaw_frozen", None)
            goal_yaw = frozen if frozen is not None else (float(pose[2]) if pose is not None else 0.0)
    except (TypeError, ValueError):
        goal_yaw = float(pose[2]) if pose is not None else 0.0
    if external_yaw is not None:
        goal_yaw = external_yaw
    render_revision_key = (
        int(render_rev), seq, plan_seq, global_seq, risk_seq, inflated_seq,
        model_key, goal_xy, bool(plan_active), bool(global_active), bool(goal_failed),
    )
    view_params = (
        str(UI["src"].value), str(UI.get("render").value) if UI.get("render") else '',
        round(view["x0"], 3), round(view["y0"], 3), round(view["size_m"], 3),
        round(ground, 3), round(float(goal_yaw), 4), arrow_yaw, trail_on, missed_on,
        lidar_ring_on, inflated is not None, bool(envelope),
    )
    snapshot_cls = globals().get("DisplaySnapshotKey")
    process_cache = globals().get("PROCESS_RENDER_CACHE")
    snapshot_key = (snapshot_cls(render_revision_key, view_params)
                    if snapshot_cls is not None else (render_revision_key, view_params))

    layers = dict(_GRID_BASE_PTS)
    with STATE.lock:
        fitted = getattr(STATE, "ground_model", None)
        planning_status = dict(getattr(STATE, "planning_status", {}) or {})
        global_grid = getattr(STATE, "global_grid", None)
        snapshot = getattr(STATE, "planning_grid", None)
        margin = (getattr(STATE, "scene_status", {}) or {}).get("environment_margin_m")
        current_goal = int(getattr(STATE, "plan_goal_ns", 0) or 0)

    def render_snapshot():
        if grids:
            return _render_occupancy_frame(
                grids, view, ground, pose, _pose_z, observed, inflated,
                model_polygons, envelope, trail, goal_xy, plan_xy, plan_active,
                goal_failed, global_xy, global_active, trail_on, blocked,
                goal_yaw, style, GRID_MAX_N, missed_on, lidar_ring_on,
                layers=layers, arrow_yaw=arrow_yaw, planning_status=planning_status,
                global_grid=global_grid, snapshot=snapshot, margin=margin,
                current_goal=current_goal)
        return _render_grid_frame(
            points, view, ground, dynamic_points, pose, _pose_z, observed,
            inflated, model_polygons, envelope, trail, goal_xy, plan_xy,
            plan_active, goal_failed, global_xy, global_active, trail_on, risk,
            blocked, style, missed_on, lidar_ring_on,
            layers=layers, arrow_yaw=arrow_yaw, fitted=fitted)

    if process_cache is not None:
        source, zmin, zmax = await asyncio.to_thread(
            process_cache.get_or_render, snapshot_key, render_snapshot)
    else:  # isolated function tests
        source, zmin, zmax = await asyncio.to_thread(render_snapshot)
    if not UI.available:
        return
    image_source=source or _BLANK_PNG
    if image_source!=_GRID_CACHE.get('image_source'):
        UI["map_image"].set_source(image_source)
        _GRID_CACHE['image_source']=image_source
    if source is None:
        if UI.get("grid_info"):
            UI["grid_info"].set_text(f"{label} 当前高度范围内无点，保持上一帧；请检查地面 z")
        return
    _GRID_VIEW.clear()
    _GRID_VIEW.update(view)
    if UI.get('navigation_mode') is not None:
        _update_route_overlay()
    _GRID_CACHE["key"] = key
    if UI.get("grid_info"):
        count_text=(f"{len(points)} pts" if points is not None else
                    (f"栅格 {grids[0][0].shape[1]}×{grids[0][0].shape[0]}" if grids and grids[0]
                     else "栅格"))
        with STATE.lock:
            ref_g=getattr(STATE,'ref_grid',None);live_g=getattr(STATE,'live_grid',None)
            _sc=dict(getattr(STATE,'scene_status',{}) or {})
        grid_txt=(f"栅格 ref={'有' if ref_g else '无'}/live={'有' if live_g else '无'}")
        _align_txt = ""
        if "prior_inlier_ratio" in _sc:
            _inl = float(_sc.get("prior_inlier_ratio", 0.0) or 0.0) * 100.0
            if _sc.get("posterior_write_frozen"):
                _fr = str(_sc.get("posterior_freeze_reason", "drift"))
                _corr = _sc.get("align_correction_xyyaw") or [0.0, 0.0, 0.0]
                _align_txt = (
                    f" · ⚠漂移已冻结写入({_fr}, 重合{_inl:.0f}%"
                    + (f", 建议Δ={_corr[0]:+.2f},{_corr[1]:+.2f}m/{math.degrees(_corr[2]):+.1f}°"
                       if _sc.get("align_suggestion_ready") else "")
                    + ")"
                )
            else:
                _align_txt = f" · 底图重合 {_inl:.0f}%"
        UI["grid_info"].set_text(
            f"{label} · {count_text} · {grid_txt}{_align_txt} · z [{zmin:.2f}, {zmax:.2f}] · "
            f"ground {ground:.2f} · {size_m:.0f} m 视野 · "
            + ('URDF关节投影 · ' if model_polygons else f'模型未就绪：{model_error} · ')
            + ('紫色包络就绪 · ' if envelope else '等待机器人审核包络 · ')
            + ('环境膨胀层就绪 · ' if inflated is not None else '等待环境膨胀层 · ')

            + (f"实时层 {STATE.age_of('bridge_cloud')*1000:.0f} ms"
               if STATE.age_of('bridge_cloud') is not None and STATE.age_of('bridge_cloud')<1.
               else "实时层未就绪／已过期"))

def _update_route_overlay():
    image = UI.get('map_image')
    mode = UI.get('navigation_mode')
    if image is None or mode is None:
        return
    content = ''
    if _GRID_VIEW and mode.value in ('地图巡航路线', '手动记录路线'):
        route = TASK_STATE.context or {}
        route = route.get('route')
        if route is None and not TEACH_SESSION.active:
            route = TEACH_SESSION.loaded
        points = route['points'] if route else TEACH_SESSION.points
        identity = route['map'] if route else TEACH_SESSION.identity
        try:
            map_matches = identity and Path(identity['path']) == Path(_teach_map_path()).resolve()
        except (OSError, ValueError):
            map_matches = False
        if map_matches and points:
            pixels = [_map_xy_to_pixel(p['x'], p['y'], _GRID_VIEW) for p in points]
            line = ' '.join(f'{x},{y}' for x, y in pixels)
            content = f'<polyline points="{line}" fill="none" stroke="#f9a8d4" stroke-width="2" stroke-dasharray="5 4"/>'
            content += ''.join(
                f'<circle cx="{x}" cy="{y}" r="10" fill="#831843" stroke="#f9a8d4" stroke-width="1.5"/>'
                f'<text x="{x}" y="{y}" dy=".35em" text-anchor="middle" fill="#fff" font-size="11">{i}</text>'
                for i, (x, y) in enumerate(pixels, 1)
                if 0 <= x < GRID_IMAGE_PX and 0 <= y < GRID_IMAGE_PX)
    if content != _GRID_CACHE.get('route_overlay', ''):
        image.set_content(content)
        _GRID_CACHE['route_overlay'] = content

def on_map_click(e) -> None:
    mode = _MAP_INTERACTION.get('mode')
    if mode is None:
        return
    if (mode == 'nav_goal' and UI.get('navigation_mode')
            and UI['navigation_mode'].value != '地图选点移动'):
        _set_map_interaction(None)
        notify_user("请在导航页将任务模式切换为地图选点移动", type="warning")
        return
    if not _GRID_VIEW:
        notify_user("等 2D 地图显示后再点选", type="warning")
        return
    if not (0 <= e.image_x < GRID_IMAGE_PX and 0 <= e.image_y < GRID_IMAGE_PX):
        return
    x = _GRID_VIEW["x0"] + (e.image_x / GRID_IMAGE_PX) * _GRID_VIEW["size_m"]
    y = _GRID_VIEW["y0"] + (1.0 - e.image_y / GRID_IMAGE_PX) * _GRID_VIEW["size_m"]
    if mode == 'initialpose':
        if UI.get('ip_x'):
            UI['ip_x'].value = round(x, 2)
        if UI.get('ip_y'):
            UI['ip_y'].value = round(y, 2)
        _set_map_interaction(None)
        send_initialpose()
        notify_user(f'已在地图设置初始位姿 ({x:.2f}, {y:.2f})', type='positive')
        draw_grid(force=True)
        return
    if mode == 'route_point':
        if UI['navigation_mode'].value != '地图巡航路线' or not TEACH_SESSION.active:
            _set_map_interaction(None)
            return
        if TEACH_SESSION.busy or TASK_STATE.active or TASK_STATE.context is not None:
            return
        try:
            if Path(_teach_map_path()).resolve() != Path(TEACH_SESSION.identity['path']):
                raise ValueError('当前地图已切换，请重新新建路线')
            degrees = UI['teach_yaw'].value
            with STATE.lock:
                pose = STATE.pose
            if degrees is None and pose is None:
                raise ValueError('没有当前朝向，请填写地图站点朝向')
            yaw = pose[2] if degrees is None else math.radians(float(degrees))
            TEACH_SESSION.add_map_point(x, y, yaw, UI['teach_point_name'].value, float(UI['teach_wait'].value or 0.))
            UI['teach_point_name'].value = ''
            _teach_view()
        except (ValueError, OSError, TypeError) as exc:
            notify_user(str(exc), type='warning')
        return
    if UI.get("goal_x"):
        UI["goal_x"].value = round(x, 2)
    if UI.get("goal_y"):
        UI["goal_y"].value = round(y, 2)
    if not (UI.get("goal_yaw_on") and UI["goal_yaw_on"].value):
        _freeze_goal_yaw()
    if UI.get("goal_result"):
        layer = _GRID_BASE_PTS.get('search')
        hint = '等待全局预检，发送后正式规划'
        if layer is not None:
            data, ox, oy, step = layer[:4]
            col, row = math.floor((x - ox) / step), math.floor((y - oy) / step)
            if 0 <= row < data.shape[0] and 0 <= col < data.shape[1]:
                hint = {100: '全局预检：足迹膨胀阻挡',
                        0: '全局预检：可连通，提交后检查目标朝向与足迹',
                        -1: '全局预检：当前起点不可连通'}.get(int(data[row, col]), hint)
        UI["goal_result"].set_text(f"已选点 ({x:.2f}, {y:.2f}) · {hint}")
    _set_map_interaction(None)
    notify_user(f"已选目标点 ({x:.2f}, {y:.2f})，到导航页点击发送目标", type="positive")
    draw_grid(force=True)

def _goal_failure_reason() -> str:
    with STATE.lock:
        gate = dict(STATE.goal_status)
        feas = dict(STATE.feasibility)
    from navigation_flow import describe, describe_domain
    if gate.get("goal_received") and gate.get("last_goal_accepted") is False:
        return f"目标未受理：{describe_domain(gate.get('reason'), {'stage':'goal_gate'})}"
    if feas:
        status = str(feas.get("status", "") or feas.get("reason", ""))
        reason = str(feas.get("reason", ""))
        if status in ("WAITING_FOR_BSPLINE", "STALE_BSPLINE"):
            return ("规划器没有生成 B 样条：scan_planner 可能无解，"
                    "或规划线程卡住/未响应（当前点判失败，建议重启导航）")
        if status:
            text = f"规划器反馈：{describe_domain(reason or status, {'stage':'planning_status'})}"
            ev = feas.get('fault_evidence') or {}
            if ev.get('global_start_cell') is not None:
                text += (f"；全局起点格={ev.get('global_start_cell')}，"
                         f"终点格={ev.get('global_goal_cell')}，"
                         f"起点连通域={ev.get('global_start_component')}，"
                         f"终点连通域={ev.get('global_goal_component')}")
            return text
    return "目标已接受，但 180 s 内没有新路径（规划器无输出）"

def _goal_send_blocker() -> str:
    ready = _nav_ready_state()
    if ready is None:
        return "未收到导航就绪心跳，请先启动导航"
    if ready:
        return ""
    from navigation_flow import describe
    health_age = STATE.age_of("nav_health")
    with STATE.lock:
        blockers = STATE.nav_health.get("blockers", []) if health_age is not None and health_age <= 2.0 else []
    return "导航未就绪：" + ("、".join(describe(item) for item in blockers) or "等待导航就绪")

async def send_goal() -> None:
    if TASK_STATE.active:
        notify_user('请先停止路线再发送单点目标',type='warning');return
    if not STATE.ros_ready:
        notify_user("ROS 未连接", type="negative")
        return
    try:
        x = float(UI["goal_x"].value)
        y = float(UI["goal_y"].value)
        yaw_on = bool(UI.get("goal_yaw_on") and UI["goal_yaw_on"].value)
        if yaw_on:
            yaw = math.radians(float(UI["goal_yaw"].value or 0.0))
        else:
            with STATE.lock:
                frozen = getattr(STATE, "goal_yaw_frozen", None)
                pose = STATE.control_pose or STATE.pose
            if frozen is not None:
                yaw = float(frozen)
            elif pose is not None:
                yaw = float(pose[2])
            else:
                notify_user("当前位姿不可用，无法按机身朝向发送目标", type="negative")
                return
    except (TypeError, ValueError):
        notify_user("目标 x/y/yaw 无效", type="negative")
        return
    with STATE.lock:
        pending_goal = STATE.plan_pending or STATE.global_pending
    if pending_goal:
        UI["goal_result"].set_text(
            "上一个目标仍在规划；请等它成功或失败（会自动清除）后再发新点。")
        notify_user("上一个目标仍在规划，请等待结果", type="warning")
        return
    blocker = _goal_send_blocker()
    if blocker:
        UI["goal_result"].set_text(blocker)
        notify_user(blocker, type="warning")
        return
    if not await _confirm(
            f"发送导航目标 map ({x:.2f}, {y:.2f}) yaw {math.degrees(yaw):.1f}°？\n"
            "导航是 planning-only，不会直接驱动底盘。"):
        return
    blocker = _goal_send_blocker()
    if blocker:
        UI["goal_result"].set_text(blocker)
        notify_user(blocker, type="warning")
        return
    # Another tab may have sent a goal while the confirmation dialog was open.
    with STATE.lock:
        pending_goal = STATE.plan_pending or STATE.global_pending
    if pending_goal:
        notify_user("已有目标在规划，可在导航页取消后再发送", type="warning")
        return
    WORKER.request_goal(x, y, yaw, "map")
    with STATE.lock:
        token = STATE.goal_seq
        goal_ns = STATE.plan_goal_ns
    # One shared three-minute deadline; global and local stages do not each
    # receive another three minutes. Searches continue on fresh snapshots.
    planning_deadline=time.monotonic()+180.
    global_timeout = float(os.environ.get("N01_GLOBAL_TIMEOUT_S", "180"))
    local_timeout = float(os.environ.get("N01_LOCAL_TIMEOUT_S", "180"))
    tol = float(os.environ.get("N01_PATH_GOAL_TOL_M", "0.30"))
    UI["goal_result"].set_text(
        f"目标已发布；全局 A* 阶段（≤{global_timeout:.0f} s，失败立即清除允许下一个点）…")
    push_log("info", f"导航目标已发布 ({x:.2f}, {y:.2f})；全局 A* 阶段开始")

    def fail(reason: str, phase: str, elapsed_ms: float, pts: int = 0) -> None:
        with STATE.lock:
            if STATE.goal_seq != token:return
            STATE.plan_pending = False
            STATE.global_pending = False
            STATE.goal_failed = True
        try:
            from navigation_flow import describe_domain
            reason_show = describe_domain(reason, {"stage": phase})
        except Exception:  # noqa: BLE001
            reason_show = reason
        UI["goal_result"].set_text(
            f"规划失败（{phase}）：{reason_show}；耗时 {elapsed_ms:.0f} ms；"
            "目标已清除，允许重新选点；旧路径/过期路径不计入成功。")
        push_log("err", f"目标 ({x:.2f}, {y:.2f}) {phase}失败：{reason_show}；耗时 {elapsed_ms:.0f} ms；已清除")
        notify_user(f"{phase}规划失败：{reason}", type="negative", timeout=5000)

    # Phase 1: global A* path. Fail fast; do not keep the goal pending.
    global_ok = False
    global_ms = 0.0
    global_deadline = min(planning_deadline,time.monotonic() + max(3.0, global_timeout))
    while time.monotonic() < global_deadline:
        await asyncio.sleep(0.1)
        with STATE.lock:
            seq = STATE.goal_seq
            g_success_ns = STATE.global_success_ns
            g_pts = STATE.global_pts
            g_distance = STATE.global_goal_distance
            gate = dict(STATE.goal_status)
            planning_status=dict(getattr(STATE,'planning_status',{}))
        if seq != token:
            return
        if planning_status.get('goal_id')==goal_ns and planning_status.get('phase')=='GLOBAL_FAILED':
            reason=str(planning_status.get('reason','global_no_route'))
            from navigation_flow import describe
            fail(describe(reason), '全局 A*', max(0.,(time.time_ns()-goal_ns)/1e6))
            return
        if g_success_ns and g_success_ns >= goal_ns:
            global_ms = max(0.0, (g_success_ns - goal_ns) / 1e6)
            if g_distance is not None and g_distance > tol:
                # The previous goal can still be replanning when this request
                # is queued. A newly stamped old-goal path is not a failure
                # response to this goal; wait for its matching endpoint.
                continue
            global_ok = True
            push_log("ok", f"全局 A* 成功：{g_pts} 点，耗时 {global_ms:.0f} ms")
            break
        if gate.get("goal_id") == goal_ns and gate.get("last_goal_accepted") is False:
            reason = str(gate.get("reason", "goal_rejected"))
            fail(f"Goal Gate 拒绝（{reason}）", "全局 A*", 0.0)
            return
    if not global_ok:
        fail(f"全局 A* 未在 {global_timeout:.0f} s 内生成到目标的路径",
             "全局 A*", global_timeout * 1000.0)
        return

    # Phase 2: native local SCAN execution proposal.
    UI["goal_result"].set_text(
        f"全局 A* 成功（{global_ms:.0f} ms）；局部 SCAN 阶段（≤{local_timeout:.0f} s）…")
    local_ok = False
    local_ms = 0.0
    last_planning_reason = ""
    local_start = time.monotonic()
    local_deadline = min(planning_deadline, local_start + max(3.0, local_timeout))
    while time.monotonic() < local_deadline:
        await asyncio.sleep(0.1)
        with STATE.lock:
            seq = STATE.goal_seq
            l_success_ns = STATE.plan_success_ns
            l_pts = STATE.plan_pts
            l_active = STATE.plan_active
            gate = dict(STATE.goal_status)
            planning_status=dict(getattr(STATE,'planning_status',{}))
        if seq != token:
            return
        if l_success_ns and l_success_ns >= goal_ns:
            local_ms = max(0.0, (l_success_ns - goal_ns) / 1e6)
            local_ok = True
            with STATE.lock:
                STATE.goal_failed = False
                STATE.plan_pending = False
                STATE.global_pending = False
            UI["goal_result"].set_text(
                f"规划成功：全局 {g_pts} 点（{global_ms:.0f} ms）+ 局部 {l_pts} 点（{local_ms:.0f} ms）"
                + ("（局部当前有效）" if l_active else "（局部已过期，但本次曾成功）"))
            push_log("ok", f"目标 ({x:.2f}, {y:.2f}) 规划成功：全局 {g_pts} 点/{global_ms:.0f} ms + 局部 {l_pts} 点/{local_ms:.0f} ms")
            return
        if gate.get("goal_id") == goal_ns and gate.get("last_goal_accepted") is False:
            reason = str(gate.get("reason", "goal_rejected"))
            fail(f"Goal Gate 拒绝（{reason}）", "局部", 0.0)
            return
        if planning_status.get("goal_id")==goal_ns:
            stage=str(planning_status.get("recovery_stage",""))
            phase=str(planning_status.get("phase",""))
            if stage=="wait" or phase=="WAITING_FOR_CLEARANCE":
                from navigation_flow import describe
                fail(f"局部规划进入等待恢复：{describe(planning_status.get('reason'))}"
                     "（目标保留；可在“恢复策略”面板点“继续任务”，或移开障碍后重新规划）",
                     "局部", max(0.0,(time.monotonic()-local_start)*1000.0))
                return
            reason_txt=str(planning_status.get("local_reason") or planning_status.get("reason") or "")
            if phase in ("LOCAL_FAILED","GLOBAL_FAILED") and reason_txt:
                last_planning_reason=reason_txt
    from navigation_flow import describe
    detail=(f"最后原因：{describe(last_planning_reason)}；" if last_planning_reason else "")
    fail(f"全局路线已生成，局部搜索在 {local_timeout:.0f} s 内尚未找到可执行曲线（不等于确定无路）。{detail}"
         "可查看“运行流程”的根因链",
         "局部", local_timeout * 1000.0)

async def _restart_fast_lio_localization(path: str) -> bool:
    """Replace only the GUI-owned FAST-LIO localization desk with a new map."""
    output = str(UI['fast_lio_map'].value or DEFAULT_FAST_LIO_MAP).strip() \
        if UI.get('fast_lio_map') else DEFAULT_FAST_LIO_MAP
    if not output.lower().endswith('.pcd'):
        output = DEFAULT_FAST_LIO_MAP
    if not PROCS.running('desk') or PROCS.desk_mode != 'fast_lio_loc':
        return False
    if UI.get('svc_result'):
        UI['svc_result'].set_text(
            f"正在切换 FAST-LIO2 参考地图：{path}\n仅重启定位 desk，导航/底盘保持不变…")
    await asyncio.to_thread(PROCS.stop, 'desk')
    PROCS.desk_mode = ''
    with STATE.lock:
        _clear_fast_status_locked()
        STATE.loc.update(session='—', map_loaded=None, reloc_ok=None, reloc_fitness=None)

    # The process group is gone, but DDS discovery/node census can trail it for
    # a few refreshes.  Wait briefly instead of spawning into a stale conflict.
    fast_names = set(FAST_LIO_NODES) | {
        LOC_NODE, MAP_NODE, '/n01/fast_lio/mapping',
        '/n01_fast_lio_relocalizer', '/n01_fast_lio_pose_adapter',
        '/n01_localization_adapter', '/n01_ground_reference',
        '/n01_live_scan_bridge',
    }
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline:
        with STATE.lock:
            residue = [r.get('name') for r in STATE.node_rows
                       if r.get('name') in fast_names and r.get('count', 0) > 0]
        if not residue:
            break
        await asyncio.sleep(0.2)
    ok = await asyncio.to_thread(
        ProcManager.start_fast_lio, PROCS, 'loc', path, output,
        record_bag=False, allow_navigation_nodes=True)
    if ok:
        with STATE.lock:
            STATE.loc['map_path'] = path
        if UI.get('nav_pcd'):
            UI['nav_pcd'].value = path
        push_log('ok', f'FAST-LIO2 定位 desk 已用新地图重启：{path}')
    return bool(ok)

def _localization_map_services_ready() -> bool:
    """Return whether parameter update and vendor map loading are both ready."""
    set_clients = getattr(WORKER, 'param_set_clients', {})
    service_clients = getattr(WORKER, 'srv_clients', {})
    set_client = set_clients.get('loc') if hasattr(set_clients, 'get') else None
    load_client = service_clients.get('load_map') if hasattr(service_clients, 'get') else None
    if set_client is None or load_client is None:
        # Compatibility for dependency-light tests and injected legacy workers.
        with STATE.lock:
            return bool(STATE.loc_node_up)
    try:
        return bool(set_client.service_is_ready() and load_client.service_is_ready())
    except (AttributeError, RuntimeError):
        return False

async def apply_map_path(*, activate: bool = True, wait_for_service_s: float = 12.0,
                         notify_result: bool = True) -> bool:
    """Load the selected map after asynchronously waiting for vendor services."""
    def _notify(message: str, **kwargs) -> None:
        if notify_result:
            notify_user(message, **kwargs)

    if TASK_STATE.active or PROCS.running('execution'):
        _notify('请先停止当前导航任务，再更换定位地图',type='warning');return False
    if PROCS.desk_mode in ('mapping', 'fast_lio_mapping') and PROCS.running('desk'):
        _notify('请先结束建图，再启动定位并加载 PCD', type='info')
        return False
    path = _validate_selected_localization_map(notify=notify_result)
    if not path:
        return False
    backend = (UI["slam_backend"].value
               if UI.get("slam_backend") else BACKEND_VENDOR)
    running_mode = PROCS.desk_mode if PROCS.running('desk') else ''
    if running_mode == 'fast_lio_loc':
        ok = await _restart_fast_lio_localization(path)
        if UI.get('svc_result'):
            UI['svc_result'].set_text(
                (f"FAST-LIO2 已切换地图并重新开始 3D-BBS/ICP：{path}" if ok else
                 "FAST-LIO2 地图切换失败；定位 desk 已停止，请查看日志后重试。"))
        _notify("FAST-LIO2 地图切换成功" if ok else "FAST-LIO2 地图切换失败",
                type="positive" if ok else "negative")
        return bool(ok)
    if backend == BACKEND_FAST_LIO and not running_mode:
        if UI.get("nav_pcd"):
            UI["nav_pcd"].value = path
        if UI.get("svc_result"):
            UI["svc_result"].set_text(
                f"FAST-LIO2 定位参考地图已选择：{path}\n启动定位时自动执行 3D-BBS/ICP。")
        _notify("FAST-LIO2 参考地图已选择", type="positive")
        return True
    with STATE.lock:
        ros_ready = STATE.ros_ready
    if not ros_ready:
        UI["svc_result"].set_text("ROS worker 尚未连接；先等顶部显示 ROS ✓ 再试。")
        _notify("ROS 未连接", type="negative")
        return False
    # The process can be alive for several seconds before both DDS services are
    # advertised. Keep the NiceGUI event loop responsive while waiting.
    wait_s = max(0.0, float(wait_for_service_s))
    deadline = time.monotonic() + wait_s
    services_ready = _localization_map_services_ready()
    while not services_ready and time.monotonic() < deadline and PROCS.running('desk'):
        await asyncio.sleep(min(0.25, max(0.01, deadline - time.monotonic())))
        services_ready = _localization_map_services_ready()
    if not services_ready:
        UI["svc_result"].set_text(
            "自动加载地图等待超时：/localization_lite_node 的 "
            "set_parameters/load_map 服务尚未就绪。\n"
            "定位 desk 若仍在运行，请稍后点“切换/重载地图”。")
        _notify("定位地图服务未就绪，请稍后点击切换/重载地图", type="warning")
        return False
    UI["svc_result"].set_text(f"设置 map_path={path} …")
    try:
        cp = None
        text = ""
        for attempt in range(3):
            cp = await asyncio.to_thread(
                subprocess.run,
                ["ros2", "param", "set", LOC_NODE, "map_path", path],
                capture_output=True, text=True, timeout=15, check=False)
            text = (cp.stdout or "") + (cp.stderr or "")
            if cp.returncode == 0:
                break
            if "Node not found" not in text:
                break
            # ros2 CLI graph can lag a just-started node; retry a couple times.
            await asyncio.sleep(1.0)
        if cp is None or cp.returncode != 0:
            if "Node not found" in text:
                UI["svc_result"].set_text(
                    "设置 map_path 失败：/localization_lite_node 未发现。\n"
                    "请先启动定位 desk，等节点上线后再点“加载 PCD 地图”。\n\n"
                    + text[-1200:])
                _notify("定位节点未运行", type="negative")
            else:
                UI["svc_result"].set_text(f"设置 map_path 失败：{text[-2000:]}")
            return False
        UI["svc_result"].set_text(text[-1000:] + "\n正在调用 load_map …")
        await srv_click("load_map")
        if activate:
            await srv_click("activate_localization")
            UI["svc_result"].set_text(
                text[-1000:] + "\n已依次请求 load_map → activate_localization。")
        with STATE.lock:
            STATE.loc['map_path'] = path
        if UI.get('nav_pcd'):
            UI['nav_pcd'].value = path
        if UI.get("auto_reloc_on") and UI["auto_reloc_on"].value:
            ui.timer(1.5, _auto_reloc_after_load, once=True)
        _notify("定位地图已加载", type="positive")
        return True
    except Exception as exc:  # noqa: BLE001
        UI["svc_result"].set_text(f"设置 map_path 异常：{type(exc).__name__}: {exc}")
        push_log('err', f'加载/切换地图异常：{type(exc).__name__}: {exc}')
        _notify("定位地图加载失败，请查看日志", type="negative")
        return False

async def guarded_apply_map_path():
    return await run_with_busy_guard('slam', apply_map_path)

def refresh_backend_descriptions() -> None:
    if not UI.get('slam_backend') or not ui_callback_allowed("slam-backend"):
        return
    text = workflow_help(UI['slam_backend'].value == BACKEND_FAST_LIO)
    for key, value in [('backend_help', text['summary']),
                       ('loc_workflow', text['workflow']),
                       ('loc_map_action', text['map_action'])]:
        if UI.get(key):
            _set(UI[key], value)
    if UI.get("map_save_dir"):
        path = (DEFAULT_FAST_LIO_MAP if UI['slam_backend'].value == BACKEND_FAST_LIO
                else str(SLAM_MAPS_DIR))
        with ui_sync_guard("mapping-output") as entered:
            if entered and UI["map_save_dir"].value != path:
                UI["map_save_dir"].value = path

async def inspect_selected_bag() -> None:
    field = UI['loc_bag_result']
    field.set_text('正在只读核验 bag 元数据…')
    try:
        data = await asyncio.to_thread(inspect_bag, str(UI['loc_bag_path'].value or '').strip())
        field.set_text(f'{data["duration_s"]:.1f}s · {data["message_count"]:,}条 · '
                       f'{len(data["topics"])}个话题；未回放，未作为导航输入。'
                       + (' 提示：' + '；'.join(data['warnings']) if data['warnings'] else '')
                       + ' 与当前 PCD 的对应关系需核对建图记录。')
    except (OSError, ValueError, KeyError, TypeError) as exc:
        field.set_text(f'bag 核验失败：{exc}')

async def run_tf_check() -> None:
    script = os.path.join(NAV_REPO, "scripts", "n01_frame_contract_check.py")
    if not os.path.isfile(script):
        UI["tf_check"].set_text(f"找不到 TF 检查脚本：{script}")
        return
    UI["tf_check"].set_text("正在执行只读 TF 检查…")
    try:
        cp = await asyncio.to_thread(
            subprocess.run, [sys.executable, script], capture_output=True,
            text=True, timeout=30, check=False)
        text = (cp.stdout or "") + (cp.stderr or "")
        UI["tf_check"].set_text(text[-6000:] or f"exit={cp.returncode}")
    except Exception as exc:  # noqa: BLE001
        UI["tf_check"].set_text(f"TF 检查失败：{type(exc).__name__}: {exc}")

def _age_text_for(key: str) -> str:
    age = STATE.age_of(key)
    return "—" if age is None else (f"{age * 1000:.0f} ms" if age < 0.5 else f"{age:.1f} s")

# ---------------------------------------------------------------------------
# Modular console: overall lifecycle -> mapping -> localization -> navigation
# ---------------------------------------------------------------------------
SERVICE_LABELS = {
    "activate_localization": "激活定位",
    "deactivate_localization": "停止定位服务",
    "enter_tracking": "进入跟踪",
    "enter_relocalization": "进入重定位",
    "activate_mapping": "激活建图服务",
    "save_map": "保存地图快照",
    "deactivate_mapping": "结束建图",
    "load_map": "加载地图",
}

def _fresh_color(age):
    if age is None:
        return MUTED
    if age <= 0.5:
        return COL_OK
    if age <= 2.0:
        return COL_WARN
    return COL_ERR

def _fresh_text(age):
    if age is None:
        return "—"
    if age < 0.5:
        return f"{age * 1000:.0f} ms"
    return f"{age:.2f} s"

def _worst_age(*ages) -> float | None:
    """取多个年龄中最老的一个；全部无数据时返回 None。"""
    present = [a for a in ages if a is not None]
    return max(present) if present else None

def _update_fresh(labels) -> None:
    if labels is None:
        return
    # New modular page stores a single label here; older tab builders pass a
    # {topic_key: label} mapping. Accept both instead of crashing the refresh.
    if hasattr(labels, "items"):
        for key, label in labels.items():
            age = STATE.age_of(key)
            _set(label, _fresh_text(age), _fresh_color(age))
        return
    age = STATE.age_of("input_cloud")
    _set(labels, _fresh_text(age), _fresh_color(age))

async def start_full_stack() -> None:
    """Start the normal localization + navigation stack, not mapping."""
    with STATE.lock:
        map_up = STATE.map_node_up
        loc_up = STATE.loc_node_up
    if map_up:
        notify_user("建图正在运行：建图与定位互斥，请先结束建图", type="warning")
        return
    if not loc_up:
        await lifecycle_start_slam("loc")
        for _ in range(40):
            with STATE.lock:
                loc_up = STATE.loc_node_up
            if loc_up:
                break
            await asyncio.sleep(0.5)
        if not loc_up:
            notify_user("定位节点未上线，未继续启动导航；请查看顶部错误/日志",
                      type="negative")
            return
    await navigation_action("start")

async def start_slam_rviz(mode: str) -> None:
    """Start the RViz profile matching the selected localization backend."""
    if PROCS.running("rviz"):
        await asyncio.to_thread(PROCS.stop, "rviz")
    display_text, available, _fallback = _display_info()
    if not available:
        push_log("err", f"RViz2 无法启动：{display_text}")
        notify_user(display_text, type="negative")
        return
    UI["viz_mode"].value = "定位视图" if mode == "loc" else "建图视图"
    backend = (UI["slam_backend"].value
               if UI.get("slam_backend") else BACKEND_VENDOR)
    mode_label = "定位视图" if mode == "loc" else "建图视图"
    backend_label = "FAST-LIO2" if backend == BACKEND_FAST_LIO else "甲方"
    label = f"{backend_label} {mode_label}"
    if not await _confirm(f"将启动 {label}，用于点云检查和手动重定位。确认？"):
        return
    ok = (PROCS.start_fast_lio_rviz()
          if backend == BACKEND_FAST_LIO
          else PROCS.start_rviz(mode))
    notify_user("RViz 已启动" if ok else "RViz 启动失败，请查看运行日志",
              type="positive" if ok else "negative")

async def start_nav_visualization() -> None:
    with STATE.lock:
        names = {r["name"] for r in STATE.node_rows}
    if names & {"/n01_live_navigation_rviz", "/n01_navigation_rviz", "/n01_rviz"}:
        notify_user("导航启动时已自带 RViz，无需重复启动", type="warning")
        return
    if PROCS.running("nav_rviz"):
        notify_user("导航 RViz 已在运行", type="warning")
        return
    _text, available, _fallback = _display_info()
    if not available:
        push_log("err", f"导航 RViz 无法启动：{_text}")
        notify_user(_text, type="negative")
        return
    if await _confirm("将打开导航 RViz：参考环境表面、实时障碍轮廓、机器人模型与执行路径。确认？"):
        if not PROCS.start_nav_rviz():
            notify_user("导航 RViz 启动失败；请查看运行日志", type="negative")
            return
        await asyncio.sleep(1.0)
        if not PROCS.running("nav_rviz"):
            msg = ("导航 RViz 启动后立即退出：DISPLAY/X 服务器不可用或无权限。"
                   "请在有桌面的终端设置 DISPLAY/XAUTHORITY，或使用 Foxglove。")
            push_log("err", msg)
            notify_user(msg, type="negative", timeout=5000)

        else:
            notify_user("导航 RViz 启动成功", type="positive")

async def stop_nav_visualization() -> None:
    await asyncio.to_thread(PROCS.stop, "nav_rviz")

async def stop_navigation_module() -> None:
    # Stop the module's standalone RViz first, then the nav lifecycle.
    await asyncio.to_thread(PROCS.stop, "nav_rviz")
    await navigation_action("stop")

async def sync_nav_pcd() -> None:
    with STATE.lock:
        path = str(STATE.loc.get("map_path", "") or "")
    if not path or not os.path.isfile(path):
        notify_user("定位当前没有可用的 map_path；先加载地图", type="negative")
        return
    if UI.get("nav_pcd"):
        UI["nav_pcd"].value = path
    notify_user("已同步定位当前地图到导航 PCD；启动导航时生效", type="positive")

async def navigation_ground_model(path=None):
    if path is None:
        path = str(UI['nav_pcd'].value or '') if UI.get('nav_pcd') else ''
    with STATE.lock:
        pose = STATE.pose
    return await asyncio.to_thread(_fit_navigation_plane, path, pose)

async def sync_nav_ground(silent: bool = False) -> None:
    try:
        plane, xy = await navigation_ground_model()
    except (ValueError, OSError) as exc:
        if not silent:
            push_log('err', f'同步地面失败：{exc}')
            notify_user(f'同步地面失败：{exc}', type='negative')
        return
    ground = float(plane.height(*xy))
    for name in ('nav_ground_z', 'ground_z'):
        if UI.get(name):
            UI[name].value = round(ground, 3)
    draw_grid(force=True)
    msg = (f'已自动同步地面 {ground:+.3f} m（支持{plane.support}点，残差P95={plane.residual*1000:.0f} mm）'
           if silent else
           f'地图拟合地面 {ground:+.3f} m，支持{plane.support}个回波点，'
           f'残差P95={plane.residual*1000:.0f} mm；已保存，重启后按地图恢复')
    push_log('info', msg)
    if not silent:
        notify_user(msg, type='positive')

async def run_geometry_calibration() -> None:
    """One-click latest-mesh geometry capture; never applies safety values."""
    if not UI.available:
        return
    script = REPO_ROOT / "scripts" / "n01_latest_geometry_calibration.py"
    result = UI.get("cal_result")
    status = UI.get("cal_status")
    if not script.is_file():
        if result:
            result.set_text(f"标定脚本不存在：{script}")
        return
    if status:
        status.set_text("一键标定：采集中，请保持机器人静止、tracking 有效…")
    push_log("info", "一键标定开始：采集最新 mesh footprint / body z / 地面 / self-filter 证据")
    try:
        cp, data = await _run_geometry_calibration_job(script)
    except subprocess.TimeoutExpired:
        if status:
            status.set_text("一键标定超时：请确认 /body_pose、ground_reference、/joint_states 正常")
        push_log("err", "一键标定超时")
        return
    except Exception as exc:  # noqa: BLE001
        if status:
            status.set_text(f"标定完成但读取 JSON 失败：{exc}")
        push_log("err", f"一键标定 JSON 读取失败：{exc}")
        return
    out = (cp.stdout or "") + (cp.stderr or "")
    if cp.returncode != 0:
        if status:
            status.set_text("一键标定失败；见运行日志")
        if result:
            result.set_text(out[-5000:])
        push_log("err", f"一键标定失败 exit={cp.returncode}")
        return
    extent = data.get("footprint_extent_m") or [0, 0]
    err = data.get("wheel_bottom_vs_floor_m")
    text = (
        f"footprint: {extent[0]:.3f} × {extent[1]:.3f} m\n"
        f"body z: {data.get('body_pose_xyz_m', [0,0,0])[2]:.4f} m\n"
        f"ground z@body: {data.get('ground_z_at_body_xy_m', 0):.4f} m\n"
        f"wheel bottom vs floor: {err:+.4f} m\n"
        f"body min/max z rel base: {data.get('body_min_z_rel_base_link_m',0):.4f} / "
        f"{data.get('body_max_z_rel_base_link_m',0):.4f} m\n"
        f"suggested self-filter r/zdown/zup: "
        f"{data.get('suggested_static_ego_filter_radius_m',0):.3f} / "
        f"{data.get('suggested_static_ego_filter_z_down_m',0):.3f} / "
        f"{data.get('suggested_static_ego_filter_z_up_m',0):.3f} m\n"
        f"证据文件: {path}"
    )
    if result:
        result.set_text(text)
    if status:
        status.set_text("一键标定完成（只写证据，未改安全参数）")
    push_log("ok", text.replace("\n", " | "))
    if err is not None and abs(float(err)) > .03:
        push_log("warn", f"标定高度误差 {float(err):+.3f} m；先修 ground_reference/定位，不要直接改参数")

def _worker_connected() -> bool:
    worker_connected = bool(
        WORKER.thread is not None and WORKER.thread.is_alive()
        and WORKER.connected is not None and WORKER.connected.is_set())
    # Worker 卡在 rclpy init / executor 登入超过 20 s 时报错，避免无限“连接中”。
    if (not worker_connected and WORKER.thread is not None
            and WORKER.thread.is_alive() and not STATE.ros_error):
        started = getattr(WORKER, "started_monotonic", 0.0)
        if started and time.monotonic() - started > 20.0:
            with STATE.lock:
                STATE.ros_error = (
                    "ROS Worker 初始化超过 20 秒仍未加入 Executor；"
                    "不会无限等待，也不会启动第二个 Worker。请查看运行日志。")
    if WORKER.thread is not None and not WORKER.thread.is_alive():
        with STATE.lock:
            if not STATE.ros_ready and not STATE.ros_error:
                STATE.ros_error = "ROS Worker 线程已退出，未建立 ROS 连接；请查看运行日志并重新启动 GUI。"
    if worker_connected:
        with STATE.lock:
            if STATE.ros_error:
                STATE.ros_error = ""
    return worker_connected

def refresh_console() -> None:
    cache = UI.view().caches
    path, ground, seq, event = COORDINATOR.snapshot()
    if path and cache.get('synced_nav_pcd') != path:
        if UI.get('nav_pcd'):
            UI['nav_pcd'].value = path
        cache['synced_nav_pcd'] = path
    if ground is not None and cache.get('synced_ground') != (path, ground):
        for key in ('nav_ground_z', 'ground_z'):
            if UI.get(key):
                UI[key].value = round(ground, 3)
        cache['synced_ground'] = (path, ground)
    if event and seq > cache.get('last_align_seq', 0):
        cache['last_align_seq'] = seq
        for key, field in (('ip_x', 'x'), ('ip_y', 'y'), ('ip_yaw', 'yaw_deg')):
            if UI.get(key):
                UI[key].value = event[field]
        if UI.get('ip_result'):
            UI['ip_result'].set_text(event['message'])
        notify_user(event['message'], type='positive')
    with STATE.lock:
        loc = dict(STATE.loc)
        mapping = dict(STATE.mapping)
        pose = STATE.pose
        pose_z = STATE.pose_z
        goal_status = dict(STATE.goal_status)
        nav_health = dict(STATE.nav_health)
        rows = list(STATE.node_rows)
        dups = list(STATE.dup_groups)
        loc_pts = None if STATE.loc_pts is None else len(STATE.loc_pts)
        cloud_pts = None if STATE.cloud_pts is None else len(STATE.cloud_pts)
        ros_error = STATE.ros_error
    nav_ready = _nav_ready_state()   # 心跳新鲜度门控；需在 STATE.lock 之外调用
    loc_health, loc_health_reason = "UNKNOWN", "尚无定位健康数据"
    quality, error_m = None, None
    if UI.get("live_status_strip"):
        with STATE.lock:
            live_loc = dict(STATE.loc)
            fast_status = dict(getattr(STATE, "fast_lio_relocalization", {}) or {})
            frame = (getattr(STATE, "loc_map_frame", "")
                     or str(getattr(STATE, "pose_frame", "") or "").lstrip("/"))
            scan_skew = getattr(STATE, "scan_pose_skew_ms", None)
            nav_flag = STATE.nav_ready
            scene_status = dict(getattr(STATE, "scene_status", {}) or {})
        session = str(live_loc.get("session", "") or "").lower()
        if bool(live_loc.get("reloc_ok")) and session == "tracking":
            loc_state = "locked"
        elif session in ("relocalization", "relocalizing"):
            loc_state = "relocalizing"
        else:
            loc_state = "not_started"
        scan_age = STATE.age_of("bridge_cloud")
        scan_active = scan_age is not None and scan_age <= 1.0
        nav_age = STATE.age_of("nav_ready")
        if nav_age is None or nav_age > 2.0:
            nav_state = "not_started"
        else:
            nav_state = "ready" if nav_flag else "blocked"
        quality = fast_status.get("fitness") if fast_status else None
        error_m = (fast_status.get("inlier_rmse") if fast_status
                   else live_loc.get("reloc_fitness"))
        loc_health, loc_health_reason = compute_localization_health(
            live_loc, scene_status, time.monotonic())
        if loc_health == "DRIFT":
            nav_state = "blocked"
        strip_color = (COL_ERR if loc_health == "DRIFT" else
                       COL_WARN if loc_health in ("DEGRADED", "UNKNOWN") else TEXT)
        _set(UI["live_status_strip"], format_live_status_summary(
            frame=frame, localization_state=loc_state,
            localization_quality_pct=(None if quality is None else float(quality) * 100.0),
            localization_error_m=error_m, localization_health=loc_health,
            localization_health_reason=loc_health_reason, scene_status=scene_status,
            scan_pose_skew_ms=scan_skew, scan_active=scan_active,
            navigation_state=nav_state), strip_color)
    worker_connected = _worker_connected()
    if UI.get("ros_badge"):
        if worker_connected:
            _set(UI["ros_badge"], "ROS ✓", COL_OK)
        elif ros_error:
            _set(UI["ros_badge"], "ROS 未连接", COL_ERR)
        else:
            _set(UI["ros_badge"], "ROS 连接中…", COL_WARN)
    if UI.get("ros_reason"):
        if worker_connected:
            _set(UI["ros_reason"], "executor 已接管 GUI 节点", COL_OK)
        elif ros_error:
            _set(UI["ros_reason"], f"启动失败：{ros_error[:300]}", COL_ERR)
        else:
            _set(UI["ros_reason"], "ROS worker 启动中…", COL_WARN)

    pill_base = "text-[11px] font-bold px-2 py-1 rounded-full border "
    if UI.get("pill_ros"):
        update_cached_status(
            UI["pill_ros"], "ROS · 在线" if worker_connected else "ROS · 离线",
            pill_base + ("bg-emerald-950 border-emerald-600 text-emerald-200"
                         if worker_connected else "bg-red-950 border-red-600 text-red-200"))
    loc_bad = loc_health in ("DRIFT", "DEGRADED")
    if UI.get("pill_loc"):
        loc_tone = ("bg-red-950 border-red-600 text-red-200" if loc_health == "DRIFT" else
                    "bg-amber-950 border-amber-600 text-amber-200" if loc_bad else
                    "bg-emerald-950 border-emerald-600 text-emerald-200")
        update_cached_status(UI["pill_loc"], f"定位 · {loc_health}", pill_base + loc_tone)
    if UI.get("loc_health_overlap"):
        _set(UI["loc_health_overlap"], "—" if quality is None else f"{float(quality) * 100:.1f}%")
        _set(UI["loc_health_rmse"], "—" if error_m is None else f"{float(error_m):.3f} m")
        _set(UI["loc_health_hint"], f"{loc_health} · {loc_health_reason}",
             COL_ERR if loc_health == "DRIFT" else COL_WARN if loc_bad else COL_OK)

    loc_session = str(loc.get("session", "—"))
    map_session = str(mapping.get("session", "—"))
    with STATE.lock:
        task_phase=STATE.navigation_task.phase
        nav_text=STATE.navigation_task.label
    if TASK_STATE.active and task_phase=='ARRIVED':nav_text='路线执行中 · 站点停留'
    nav_color=COL_OK if task_phase in ('READY','RUNNING','ARRIVED') else (
        COL_ERR if task_phase=='FAILED' else COL_WARN)
    if UI.get("pill_nav"):
        nav_pill, nav_tone = _navigation_pill(TASK_STATE.active, nav_ready, effective_session_mode())
        update_cached_status(UI["pill_nav"], f"导航 · {nav_pill}", pill_base + nav_tone)
    if UI.get("pill_bag"):
        bag_on = PROCS.running("bag")
        update_cached_status(
            UI["pill_bag"], "录包 · 进行中" if bag_on else "录包 · 停止",
            pill_base + ("bg-cyan-950 border-cyan-600 text-cyan-200" if bag_on else
                         "bg-slate-900 border-slate-600 text-slate-300"))
    loc_running, map_running = _slam_running()

    if UI.get("gl_loc"):
        _set(UI["gl_loc"], f"{'运行' if loc_running else '停止'} · {loc_session}",
             COL_OK if loc_running else COL_IDLE)
    if UI.get("gl_map"):
        _set(UI["gl_map"], f"{'运行' if map_running else '停止'} · {map_session}",
             COL_OK if map_running else COL_IDLE)
    if UI.get("gl_nav"):
        _set(UI["gl_nav"], nav_text, nav_color)
    if UI.get("gl_bag"):
        if PROCS.running("bag"):
            _set(UI["gl_bag"], f"录制中 · {PROCS.bag_path}", COL_OK)
        elif PROCS.bag_path:
            _set(UI["gl_bag"], f"已停止 · {PROCS.bag_path}", MUTED)
        else:
            _set(UI["gl_bag"], "—", MUTED)
    if UI.get("gl_rviz"):
        rv = []
        if PROCS.running("rviz"):
            rv.append("定位/建图 RViz")
        if PROCS.running("nav_rviz"):
            rv.append("导航 RViz")
        names = {r["name"] for r in rows}
        if names & {"/n01_live_navigation_rviz", "/n01_navigation_rviz", "/n01_rviz"}:
            rv.append("导航自带 RViz")
        _set(UI["gl_rviz"], " / ".join(rv) if rv else "未运行",
             COL_OK if rv else MUTED)

    if UI.get("map_desk"):
        _set(UI["map_desk"], "运行" if map_running else "停止",
             COL_OK if map_running else COL_IDLE)
    if UI.get("map_session"):
        _set(UI["map_session"], map_session)
    if UI.get("map_bag"):
        if PROCS.running("bag"):
            _set(UI["map_bag"], f"录制中 · {PROCS.bag_path}", COL_OK)
        elif PROCS.bag_path:
            _set(UI["map_bag"], f"已停止 · {PROCS.bag_path}", MUTED)
        else:
            _set(UI["map_bag"], "—", MUTED)
    if UI.get("map_dir"):
        _set(UI["map_dir"], str(mapping.get("save_dir", "—")))
    if UI.get("map_pts"):
        _set(UI["map_pts"], f"{cloud_pts or 0} 点")
    slam_rviz = PROCS.running("rviz")
    rviz_view = UI["viz_mode"].value if UI.get("viz_mode") else "—"
    if UI.get("map_rviz"):
        _set(UI["map_rviz"],
             f"运行 · {rviz_view}" if slam_rviz else "停止",
             COL_OK if slam_rviz else MUTED)

    match_text, match_color = _localization_match(loc, effective_session_mode())
    if UI.get("loc_match"):
        _set(UI["loc_match"], match_text, match_color)
    if UI.get("loc_pose"):
        if pose is None:
            _set(UI["loc_pose"], "—", MUTED)
        else:
            _set(UI["loc_pose"],
                 f"x={pose[0]:+.2f} y={pose[1]:+.2f} yaw={math.degrees(pose[2]):+.1f}°"
                 f" · bf_z={pose_z if pose_z is None else f'{pose_z:+.2f}'}")
    if UI.get("loc_rviz"):
        _set(UI["loc_rviz"],
             f"运行 · {rviz_view}" if slam_rviz else "停止",
             COL_OK if slam_rviz else MUTED)

    if UI.get("nav_ready"):
        _set(UI["nav_ready"], nav_text, nav_color)
    blockers = nav_health.get("blockers") if isinstance(nav_health, dict) else None
    blockers = blockers if isinstance(blockers, list) else []
    if UI.get("nav_blockers"):
        from navigation_flow import describe as _desc_blocker
        _set(UI["nav_blockers"],
             "、".join(_desc_blocker(x) for x in blockers[:4]) if blockers else "无",
             COL_WARN if blockers else COL_OK)
    if UI.get("nav_gate"):
        if goal_status and goal_status.get("goal_received", False):
            # Heartbeats always carry accepted=false; the real last result is
            # last_goal_accepted. Using heartbeat.accepted made an accepted goal
            # (reason="accepted") display as "拒绝 · accepted".
            accepted = bool(goal_status.get(
                "last_goal_accepted", goal_status.get("accepted")))
            reason = str(goal_status.get("reason", "—"))
            if accepted and reason in ("accepted", "goal_accepted"):
                reason = "已接受"
            _set(UI["nav_gate"],
                 f"{'接受' if accepted else '拒绝'} · {reason}",
                 COL_OK if accepted else COL_ERR)
        elif goal_status:
            _set(UI["nav_gate"], "等待目标", MUTED)
        else:
            _set(UI["nav_gate"], "—", MUTED)
    if UI.get("nav_pose"):
        if pose is None:
            _set(UI["nav_pose"], "—", MUTED)
        else:
            _set(UI["nav_pose"],
                 f"x={pose[0]:+.2f} y={pose[1]:+.2f} yaw={math.degrees(pose[2]):+.1f}°")
    if UI.get("nav_pcd_match"):
        nav_pcd = str(UI["nav_pcd"].value or "") if UI.get("nav_pcd") else ""
        loc_map = str(loc.get("map_path", "") or "")
        if nav_pcd and loc_map:
            try:
                same = os.path.realpath(nav_pcd) == os.path.realpath(loc_map)
            except OSError:
                same = nav_pcd == loc_map
            _set(UI["nav_pcd_match"], "一致" if same else "不一致",
                 COL_OK if same else COL_ERR)
        else:
            _set(UI["nav_pcd_match"], "—", MUTED)
    if UI.get("nav_ground_match"):
        try:
            nav_g = float(UI["nav_ground_z"].value) if UI.get("nav_ground_z") else DEFAULT_NAV_GROUND
        except (TypeError, ValueError):
            nav_g = None
        with STATE.lock:
            fitted = STATE.ground_model
        loc_g = float(fitted[0].height(*fitted[1])) if fitted is not None else None
        if nav_g is None or loc_g is None:
            _set(UI["nav_ground_match"], "—", MUTED)
        else:
            diff = abs(nav_g - loc_g)
            _set(UI["nav_ground_match"],
                 f"一致 ({diff * 1000:.0f} mm)" if diff <= 0.02
                 else f"偏差 {diff * 1000:.0f} mm",
                 COL_OK if diff <= 0.02 else COL_ERR)
    if UI.get("nav_global_plan"):
        with STATE.lock:
            global_pts = STATE.global_pts
            global_active = STATE.global_active
            global_stale = STATE.global_stale
            global_distance = STATE.global_goal_distance
            plan_active = STATE.plan_active
        # 与数据链/地图同一判据（四个条件全查）：global_active 是锁存位，
        # scan_replan_fsm 只发一次且从不清空，必须叠加 plan_active 与两条
        # 路径的存活，否则轨迹清空后 ≤2s 内这里仍会显示绿 N 点，
        # 而同页 nav_plan 已显示“已过期”。
        nav_live, plan_live = _nav_paths_live()
        effective_active = bool(global_active and plan_active and nav_live and plan_live)
        stale_now = bool(global_stale or not effective_active)
        tol = float(os.environ.get("N01_PATH_GOAL_TOL_M", "0.30"))
        endpoint = (f" · 终点偏差 {global_distance:.2f} m"
                    if global_distance is not None else "")
        if global_pts:
            color = COL_ERR if (
                global_distance is not None and global_distance > tol) else (
                COL_OK if effective_active else COL_WARN)
            _set(UI["nav_global_plan"],
                 f"{'最近 ' if stale_now else ''}{global_pts} 点"
                 f"{' · 已过期' if stale_now else ''}{endpoint}",
                 COL_IDLE if global_stale else color)
        else:
            _set(UI["nav_global_plan"], "无全局路径", MUTED)
    if UI.get("nav_plan"):
        with STATE.lock:
            plan_pts = STATE.plan_pts
            plan_active = STATE.plan_active
            plan_stale = STATE.plan_stale
            plan_pending = STATE.plan_pending
        plan_age = STATE.age_of("plan_path")
        if plan_active and plan_pts:
            _set(UI["nav_plan"],
                 f"{plan_pts} 点 · {_fresh_text(plan_age)}",
                 _fresh_color(plan_age))
        elif plan_pts:
            prefix = "等待新路径 · " if plan_pending else ""
            _set(UI["nav_plan"],
                 f"{prefix}最近 {plan_pts} 点 · 已过期" if plan_stale
                 else f"{prefix}最近 {plan_pts} 点",
                 COL_WARN)
        else:
            _set(UI["nav_plan"], "无活动候选", MUTED)
    if UI.get("nav_feasibility"):
        with STATE.lock:
            feas = dict(STATE.feasibility)
        if feas:
            status = str(feas.get("status", feas.get("reason", "—")))
            reason = str(feas.get("reason", ""))
            if status == "WAITING_FOR_BSPLINE":
                text = "等待 B 样条（规划器未生成轨迹）"
            elif status == "STALE_BSPLINE":
                text = "B 样条已过期（规划器不再更新）"
            else:
                text = status + (f" · {reason}" if reason and reason != status else "")
            _set(UI["nav_feasibility"], text,
                 COL_WARN if "WAIT" in status or "STALE" in status else COL_OK)
        else:
            _set(UI["nav_feasibility"], "—", MUTED)
    if UI.get("nav_rviz"):
        nav_rviz = PROCS.running("nav_rviz")
        names = {r["name"] for r in rows}
        nav_self = bool(names & {"/n01_live_navigation_rviz",
                                 "/n01_navigation_rviz", "/n01_rviz"})
        if nav_rviz:
            _set(UI["nav_rviz"], "独立运行", COL_OK)
        elif nav_self:
            _set(UI["nav_rviz"], "导航自带", COL_OK)
        else:
            _set(UI["nav_rviz"], "停止", MUTED)

    if UI.get("diag_topics"):
        pairs = diagnostic_topic_pairs(active_backend(), effective_session_mode())
        UI["diag_topics"].set_text(
            " · ".join(f"{name}: {_age_text_for(key)}" for name, key in pairs))
    if UI.get("diag_nodes"):
        orphans = [r["name"] for r in rows if "孤儿" in r.get("state", "")]
        UI["diag_nodes"].set_text(
            f"节点 {len(rows)} · 重名 {len(dups)} {dups[:3] if dups else ''}"
            f" · 孤儿 {len(orphans)} {orphans[:3] if orphans else ''}")

def _data_chain():
    return DataChain(STATE, active_profile(), active_backend(), effective_session_mode(), _nav_paths_live)

def _node_present(name):
    return node_present(STATE, name)

def _chain_html():
    return _data_chain().html()

def _chain_hint():
    return _data_chain().hint()

def _nav_paths_live() -> tuple[bool, bool]:
    """“规划路径仍在任务中”的唯一判据（数据链/导航页/地图共用）。

    全局路径是 transient_local 锁存快照，自身 age 无法判过期；
    可靠信号是 nav runtime 心跳 + 局部候选路径是否仍在 4 Hz 回放窗口内。
    进程被 stop/崩溃时两者都会停更，锁存位必须随之失效。
    返回 (全局路径在任务中, 局部路径在任务中)。age_of 自带锁，需在锁外调用。
    """
    nav_age = STATE.age_of("nav_ready")
    plan_age = STATE.age_of("plan_path")
    return (nav_age is not None and nav_age <= 2.0,
            plan_age is not None and plan_age <= 2.0)

def _apply_recovery():
    """Write the recovery limits to the planner node (live, no restart)."""
    from recovery_tuner import apply_async
    node=getattr(WORKER,"node",None)
    if node is None:
        if UI.get("rec_status"): UI["rec_status"].text="恢复策略：ROS 未就绪，参数未写入"
        return
    status = UI["rec_status"]

    def done(msg):
        try:
            status.text=f"恢复策略：{msg}"
        except BaseException: pass
    apply_async(node,UI["rec_local"].value,UI["rec_global"].value,UI["rec_wait"].value,done)

def _resume_recovery():
    """Release one held task; the planner validates target and scene again."""
    from recovery_tuner import resume_async
    node=getattr(WORKER,"node",None)
    ok=bool(node is not None and resume_async(node))
    if UI.get("rec_status"):
        UI["rec_status"].text="恢复策略：已发送继续请求" if ok else "恢复策略：ROS 未就绪"

_PM_LAST = {}

def _pm_key():
    return UI["pm_select"].value if UI.get("pm_select") else None

def _pm_text(key, current=None):
    from param_manager import describe
    try:
        return describe(key, current)
    except Exception:  # noqa: BLE001
        return str(key)

def _pm_select(key):
    if UI.get("pm_desc"):
        UI["pm_desc"].text = _pm_text(key, _PM_LAST.get(key))
    if UI.get("pm_value") and key in _PM_LAST:
        UI["pm_value"].value = _PM_LAST[key]

def _pm_read():
    key = _pm_key()
    node = getattr(WORKER, "node", None)
    if not key or node is None:
        UI["pm_result"].text = "ROS 未就绪"
        return
    from param_manager import read_async
    # Capture widgets now: the future callback runs on the ROS executor thread,
    # where ClientUI's context lookup is unavailable.
    result, field, desc = UI["pm_result"], UI["pm_value"], UI["pm_desc"]

    def done(value, err):
        try:
            if err:
                result.text = f"{key}: {err}"
                return
            _PM_LAST[key] = value
            field.value = value
            desc.text = _pm_text(key, value)
            result.text = f"{key}: 已读取"
        except BaseException:  # noqa: BLE001 - deleted client must not kill ROS
            return

    read_async(node, key, done)

def _pm_apply():
    key = _pm_key()
    node = getattr(WORKER, "node", None)
    if not key or node is None:
        UI["pm_result"].text = "ROS 未就绪"
        return
    from param_manager import apply_async
    result = UI["pm_result"]

    def done(msg):
        try:
            result.text = f"{key}: {msg}"
        except BaseException:  # noqa: BLE001 - deleted client must not kill ROS
            return

    apply_async(node, key, UI["pm_value"].value, done)

def _recovery_label():
    from recovery_tuner import describe
    try:
        with STATE.lock: status=dict(getattr(STATE,"planning_status",{}))
        return describe(status)
    except Exception:  # noqa: BLE001
        return "恢复策略：未触发"

_CHAIN_LAST_HTML = ""

def _run_flow_html():
    from navigation_flow import build_flow,render_flow
    with STATE.lock:
        task=STATE.navigation_task
        scene=dict(STATE.scene_status)
        scene.update(scan_freshness(getattr(STATE,'nav_scan_stamp_ns',0),time.time()))
        snapshot=(STATE.plan_goal_ns,dict(getattr(STATE,'planning_status',{})),
            dict(STATE.feasibility),dict(getattr(STATE,'slow_feedback',{})),
            scene,dict(STATE.readiness),{'phase':task.phase,'reason':task.reason})
    # age_of and readiness take STATE.lock themselves; never call under it.
    return render_flow(build_flow(*snapshot,running=_nav_ready_state() is not None,
        ages={k:STATE.age_of(v)for k,v in [('planning','planning_status'),('scene','scene_status')]}))

def _diagnostics_tab_active() -> bool:
    return bool(UI.available and UI.get('task_tabs') and UI['task_tabs'].value == '系统与诊断')

def refresh_chain() -> None:
    """实时重算数据链，但只在 HTML 真正变化时才替换 DOM。

    绿色必须每 tick 重新争取（状态来自 age_of 实时计算）；内容不变时
    跳过 innerHTML 替换，避免每 0.5 s 整块重建造成闪烁与 CPU 抖动。
    """
    if not UI.available:
        return
    diagnostics = _diagnostics_tab_active()
    if not diagnostics and getattr(UI.get('task_tabs'), 'value', None) != '导航':
        return
    if UI.get('rec_status'):
        UI["rec_status"].text=_recovery_label()
    if UI.get('run_flow_html'):
        content=_run_flow_html()
        if UI['run_flow_html'].content!=content:UI['run_flow_html'].content=content
    if not diagnostics or not UI.get("chain_html"):
        return
    global _CHAIN_LAST_HTML
    html = _chain_html()
    if html != UI["chain_html"].content:
        UI["chain_html"].content = html
        _CHAIN_LAST_HTML = html
    hint = _chain_hint()
    if UI["chain_hint"].text != hint:
        UI["chain_hint"].set_text(hint)
    if UI.get("chain_last"):
        UI["chain_last"].set_text("最后刷新 " + time.strftime("%H:%M:%S"))

def refresh_panels() -> None:
    """Refresh localization/mapping/freshness labels that refresh_console does not own."""
    if not UI.get("loc_desk"):
        return
    # Backend changes take effect on a new launch, not on the running chain.
    desk_running = PROCS.running('desk')
    for key in ('slam_backend', 'offline_map_start', 'offline_loc_start'):
        if UI.get(key):
            UI[key].set_enabled(not desk_running)
    with STATE.lock:
        loc = dict(STATE.loc)
        mapping = dict(STATE.mapping)
        fast_reloc = dict(getattr(STATE, "fast_lio_relocalization", {}) or {})
        pose = STATE.pose
        pose_z = STATE.pose_z
        n_loc = 0 if STATE.loc_pts is None else len(STATE.loc_pts)
        n_cloud = 0 if STATE.cloud_pts is None else len(STATE.cloud_pts)
    sess = str(loc.get("session", "—"))
    ml = loc.get("map_loaded")
    ro = loc.get("reloc_ok")
    fit = loc.get("reloc_fitness")
    loc_running, _ = _slam_running()
    _set(UI["loc_desk"], "运行" if loc_running else "停止",
         COL_OK if loc_running else COL_IDLE)
    _set(UI["loc_session"], f"{_session_cn(sess)} ({sess})", _session_color(sess))
    _set(UI["loc_map_loaded"], "是" if ml else ("否" if ml is False else "—"),
         COL_OK if ml else (COL_ERR if ml is False else MUTED))
    _set(UI["loc_map_path"], str(loc.get("map_path", "—")))
    _set(UI["loc_map_pts"], f"{n_loc:,}")
    pose_age = STATE.age_of("pose")
    _set(UI["loc_pose_age"], "—" if pose_age is None else
         (f"{pose_age * 1000:.0f} ms" if pose_age < 0.5 else f"{pose_age:.1f} s"),
         COL_ERR if pose_age is not None and pose_age > 2.0 else COL_OK)
    _set(UI["loc_reloc"], "是" if ro else ("否" if ro is False else "—"),
         COL_OK if ro else (COL_ERR if ro is False else MUTED))
    if fit is None:
        _set(UI["loc_fitness"], "—", MUTED)
    else:
        profile = active_profile()
        ok = float(fit) <= profile.convergence_threshold
        _set(UI["loc_fitness"], format_metric(profile, float(fit), precision=5),
             COL_OK if ok else COL_ERR)
    if fast_reloc and _fast_lio_backend_selected():
        state = str(fast_reloc.get("state", "—"))
        reason = str(fast_reloc.get("reason", "")).strip()
        detail = _fast_lio_status_text(fast_reloc)
        if reason:
            detail += f" · {reason}"
        _set(UI["loc_status"], detail, COL_OK if ro else COL_WARN)
    else:
        _set(UI["loc_status"],
             f"{sess} · map={'Y' if ml else 'N'} · reloc={'Y' if ro else 'N'}"
             f" · fit={'—' if fit is None else f'{float(fit):.3f}'}")
    _set(UI["loc_ground"],
         "请同步地图地面" if STATE.ground_model is None else
         f"{STATE.ground_model[0].height(*STATE.ground_model[1]):+.3f} m（点云拟合）")
    _set(UI["l_fresh"],
         f"cloud {_age_text('input_cloud')} · pose {_age_text('pose')}",
         _fresh_color(_worst_age(STATE.age_of("input_cloud"), STATE.age_of("pose"))))
    _set(UI["tf_check"],
         "map→base_link 有" if pose_age is not None and pose_age <= 1.0 else "—",
         COL_OK if pose_age is not None and pose_age <= 1.0 else MUTED)
    if UI.get("nav_pcd_match") and UI.get("loc_pcd_match"):
        _set(UI["loc_pcd_match"], UI["nav_pcd_match"].text)
    _set(UI["map_cloud_pts"], f"{n_cloud:,}")
    _set(UI["m_fresh"], _age_text("input_cloud"),
         _fresh_color(STATE.age_of("input_cloud")))
    if UI.get("in_cloud_age"):
        _set(UI["in_cloud_age"], _age_text("input_cloud"),
             _fresh_color(STATE.age_of("input_cloud")))
    _set(UI["n_fresh"], _age_text("body_pose"),
         _fresh_color(STATE.age_of("body_pose")))
    if UI.get("drive_ready"):
        path_age=STATE.age_of('plan_path')
        path_ok=bool(STATE.plan_active) and path_age is not None and path_age<=2.
        mapping_running = desk_running and PROCS.desk_mode in ('mapping', 'fast_lio_mapping')
        can_drive = (_nav_ready_state() is not None and STATE.goal_target is not None
                     and not mapping_running)
        reasons=[] if path_ok else ['等待SCAN轨迹；执行依据由控制器复核']
        nav_live=_nav_ready_state() is not None
        with STATE.lock:
            task=STATE.navigation_task
            task.observe_plan(path_ok,path_ok,STATE.goal_failed,nav_live,
                              '、'.join(reasons))
            task.check_feedback(time.monotonic())
            task_label=task.label;task_reason=planning_wait_description(getattr(STATE,'planning_status',{}),STATE.plan_goal_ns,task.reason);task_phase=task.phase
        color=COL_OK if task_phase in ('READY','RUNNING','ARRIVED') else COL_WARN
        if task_phase=='FAILED':color=COL_ERR
        if TASK_STATE.active and task_phase=='ARRIVED':task_label='路线执行中 · 站点停留'
        text=task_label+((' · '+task_reason) if task_reason else '')
        _set(UI['drive_ready'],text,color)
        if UI.get('nav_ready'):_set(UI['nav_ready'],task_label,color)
        if UI.get("drive_button"):
            restartable=(not PROCS.running('execution') or STATE.motion_feedback.terminal
                or STATE.motion_feedback.state=='MANUAL_OVERRIDE')
            UI["drive_button"].set_enabled(can_drive and restartable
                and not TASK_STATE.active)
    if UI.get("slow_status"):
        _set(UI["slow_status"], str(getattr(STATE, "slow_status", "") or "—"))
    if UI.get('motion_result'):
        _set(UI['motion_result'], STATE.motion_result)
    refresh_lifecycle()

def build_data_chain_panel() -> None:
    ui.add_head_html(f"<style>{CHAIN_CSS}</style>")
    with _card2("适配器链路"):
        with ui.row().classes("w-full items-center justify-between gap-2 flex-wrap"):
            UI["chain_hint"] = ui.label('').classes(
                "text-xs font-medium text-amber-300 grow min-w-0")
            with ui.row().classes("items-center gap-2 shrink-0"):
                UI["chain_last"] = ui.label("最后刷新 —").classes("text-[11px] text-slate-500")
                ui.button("刷新链路", icon="sync", on_click=refresh_chain).props("flat dense size=sm")
        with ui.expansion("实时话题与节点链路", icon="account_tree").classes(
                "w-full compact-expansion"):
            UI["chain_html"] = ui.html('', sanitize=False).classes("w-full")

def _legend_chip(dot_hex: str, label: str, line: bool = False) -> None:
    with ui.row().classes("items-center gap-1 px-1.5 py-0.5 rounded bg-slate-900/80 border border-slate-800/80"):
        style = (f"width:12px;height:3px;border-radius:2px;background:{dot_hex}"
                 if line else f"width:8px;height:8px;border-radius:2px;background:{dot_hex}")
        ui.element("span").style(style)
        ui.label(label).classes("text-[11px] text-slate-300 leading-none")

def _refresh_saved_map_selector(selected_path: str = '') -> None:
    selector = UI.get('map_path')
    if not selector:
        return
    current = str(selected_path or getattr(selector, 'value', '') or '').strip()
    opts = _saved_map_options(current)
    target = current if current in opts else (opts[0] if opts else current)
    if hasattr(selector, 'set_options'):
        selector.set_options(opts, value=target)
    else:
        selector.options = opts
        selector.value = target
    if target:
        COORDINATOR.set_fallback_map_path(target)

def _saved_map_options(current: str = '') -> list[str]:
    """Return saved PCDs newest-first for the unified localization selector."""
    candidates: dict[str, float] = {}
    for raw in (current, DEFAULT_MAP_PATH):
        path = os.path.abspath(os.path.expanduser(str(raw or '').strip()))
        if path and os.path.isfile(path):
            try:
                candidates[path] = os.path.getmtime(path)
            except OSError:
                pass
    root = Path(SLAM_MAPS_DIR)
    if root.is_dir():
        try:
            for item in root.rglob('*.pcd'):
                if item.is_file() and not item.name.endswith('.raw.pcd'):
                    candidates[str(item.resolve())] = item.stat().st_mtime
        except OSError as exc:
            push_log('warn', f'扫描已保存地图失败：{exc}')
    return [path for path, _mtime in sorted(
        candidates.items(), key=lambda pair: pair[1], reverse=True)]

def build_console_page() -> None:
    with STATE.lock:
        current_map_path = str(STATE.loc.get('map_path', '') or '')
    saved_map_options = _saved_map_options(current_map_path)
    selected_map_path = saved_map_options[0] if saved_map_options else ''
    if _saved_ground is not None:
        with STATE.lock:
            if STATE.ground_model is None:
                STATE.ground_model = (GroundPlane(**{k: _saved_ground[k] for k in ('a', 'b', 'c', 'support', 'residual')}),
                                      tuple(_saved_ground['reference_xy']))
    ui.dark_mode().enable()
    ui.add_head_html(CONSOLE_HEAD)
    _watchdog_last = {"t": time.monotonic(), "last_warn": 0.0}

    def _ui_watchdog():
        now = time.monotonic()
        lag = now - _watchdog_last["t"] - 1.0
        _watchdog_last["t"] = now
        if lag > 0.75 and now - _watchdog_last["last_warn"] > 5.0:
            _watchdog_last["last_warn"] = now
            push_log("warn", f"GUI 事件循环阻塞约 {lag*1000:.0f} ms；地图/ROS 回调可能抢占界面")

    ui.timer(1.0, _ui_watchdog)

    UI["mg_enable"] = ui.checkbox("启用节点管理", value=True).classes("hidden")
    UI["mg_mode"] = ui.select(["定位 desk", "建图 desk"], value="定位 desk").classes("hidden")
    UI["viz_mode"] = ui.select(["定位视图", "建图视图"], value="定位视图").classes("hidden")

    with ui.header().classes("console-header items-center justify-between px-3 py-1.5 gap-2"):
        with ui.row().classes("items-center gap-2 flex-wrap"):
            ui.element("span").classes("w-2.5 h-2.5 rounded-full bg-cyan-400 shadow-[0_0_8px_#22d3ee]")
            ui.label("N-01 导航避障控制台").classes("text-base font-bold text-slate-100 tracking-wide")
            UI["slam_backend"] = ui.select(
                BACKEND_OPTIONS,
                value=(BACKEND_FAST_LIO if PROCS.running('desk')
                       and str(PROCS.desk_mode).startswith('fast_lio') else _selected_backend),
                on_change=_backend_changed,
            ).classes("w-48").props("outlined dense options-dense")
            ui.button("智能 RViz", icon="visibility", on_click=start_selected_rviz)\
                .props("outline dense size=sm color=cyan-4")
        with ui.row().classes("items-center gap-1.5 flex-wrap justify-center"):
            _pill_base = "text-[11px] font-bold px-2 py-1 rounded-full border "
            UI["pill_ros"] = ui.label("ROS · 连接中").classes(_pill_base + "bg-slate-900 border-slate-600 text-slate-300")
            UI["pill_loc"] = ui.label("定位 · 未启动").classes(_pill_base + "bg-slate-900 border-slate-600 text-slate-300")
            UI["pill_nav"] = ui.label("导航 · 未启动").classes(_pill_base + "bg-slate-900 border-slate-600 text-slate-300")
            UI["pill_bag"] = ui.label("录包 · 停止").classes(_pill_base + "bg-slate-900 border-slate-600 text-slate-300")
        with ui.row().classes("items-center gap-1.5 flex-wrap justify-end"):
            UI["ros_reason"] = ui.label("ROS worker 启动中…").classes(
                "text-[11px] text-slate-400 max-w-[240px] truncate hidden xl:inline")
            UI["ros_badge"] = ui.label("ROS 未连接").classes("hidden")
            ui.button("急停 / 停车", icon="emergency", on_click=stop_navigation_motion)\
                .props("color=negative unelevated dense")
            ui.button("停止全部模块", on_click=confirm_stop_managed_all)\
                .props("outline color=negative dense size=sm")

    # 左右分栏主工作台：左侧常驻无网格地图，右侧分栏控制与诊断，告别频繁上下翻页
    with ui.element("div").classes("w-full max-w-[1920px] mx-auto px-3 py-2.5"):
        with ui.element("div").classes("grid grid-cols-1 lg:grid-cols-12 gap-3 items-start w-full"):
            # ==================== 左栏：常驻实时地图工作区 ====================
            with ui.element("div").classes("col-span-1 lg:col-span-5 lg:sticky lg:top-[52px] w-full"):
                with _card2("实时地图"):
                    def _map_source_changed(_event=None):
                        with STATE.lock:
                            STATE.clear_path_display()
                        draw_grid(force=True)

                    with ui.row().classes("w-full items-center gap-1.5 flex-wrap"):
                        UI["view_layout"] = ui.toggle(["双视图", "2D", "3D"], value="2D")
                        for _preset in (10, 20, 40):
                            ui.button(f'{_preset}m', on_click=lambda p=_preset: _set_view_range(p))\
                                .props('flat dense size=sm').classes('px-1.5 text-slate-300')
                        ui.button("全图", on_click=fit_full_map).props('outline dense size=sm color=cyan-4')
                        UI['set_initialpose_mode'] = ui.button(
                            '设初始位姿', on_click=lambda: toggle_map_interaction('initialpose')
                        ).props('outline dense size=sm')
                        UI['set_goal_mode'] = ui.button(
                            '设目标点', on_click=lambda: toggle_map_interaction('nav_goal')
                        ).props('outline dense size=sm')
                        ui.button(
                            '取消当前操作', on_click=cancel_active_interaction
                        ).props('flat dense size=sm color=slate-4')

                    def _overlay_toggled(_event=None):
                        if UI.available:
                            controller = UI.view().caches.get("scene_3d")
                            if controller is not None:
                                controller.set_overlays(
                                    bool(UI["missed_on"].value), bool(UI["lidar_ring_on"].value),
                                    bool(UI["raw_3d_on"].value), bool(UI["trail_on"].value),
                                    bool(UI["chase_3d_on"].value))
                            UI.view().caches["map_3d_last_s"] = -math.inf
                            if not UI.view().caches.get("map_3d_busy"):
                                task = asyncio.create_task(draw_3d(force=True))
                                UI.view().tasks.add(task)
                                task.add_done_callback(UI.view().tasks.discard)
                        draw_grid(force=True)

                    with ui.expansion("图层与视图微调", icon="layers").classes("w-full compact-expansion"):
                        with ui.row().classes("w-full items-center gap-2 flex-wrap p-2"):
                            UI['src'] = ui.select(
                                ['自动', '导航', '诊断', '建图', '定位'], value='自动',
                                label='数据源', on_change=_map_source_changed
                            ).props('outlined dense').classes('w-24')
                            UI['render'] = ui.select(
                                ['标准地图', '原始点云'], value='标准地图', label='渲染',
                                on_change=lambda _: draw_grid(force=True)
                            ).props('outlined dense').classes('w-28')
                            UI['range'] = ui.number(
                                '视野[m]', value=100, min=5, max=200, step=5, format='%.0f',
                                on_change=lambda _: draw_grid(force=True)
                            ).props('outlined dense').classes('w-20')
                            UI['ground_z'] = ui.number(
                                '地面z', value=DEFAULT_NAV_GROUND, format='%.2f',
                                on_change=lambda _: draw_grid(force=True)
                            ).props('outlined dense').classes('w-20')
                            UI['quick_align'] = ui.button(
                                "快速对齐", on_click=guarded_quick_align_to_prior
                            ).props('outline dense size=sm color=amber-4')
                        with ui.row().classes("items-center gap-2.5 flex-wrap px-2"):
                            UI['inflate_on'] = ui.checkbox(
                                '膨胀边界', value=False, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-slate-300')
                            UI['trail_on'] = ui.checkbox(
                                '历史轨迹', value=False, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-slate-300')
                            UI['missed_on'] = ui.checkbox(
                                '漏检/盲区', value=False, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-slate-300')
                            UI['lidar_ring_on'] = ui.checkbox(
                                '雷达范围', value=False, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-slate-300')
                            UI['raw_3d_on'] = ui.checkbox(
                                '3D原始点云', value=False, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-slate-300')
                            UI['urdf_3d_on'] = ui.checkbox(
                                '精细 URDF', value=False, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-slate-300')
                            UI['chase_3d_on'] = ui.checkbox(
                                '3D跟随视角', value=True, on_change=_overlay_toggled
                            ).props('dense').classes('text-xs text-cyan-300')
                            UI['auto_align_on'] = ui.checkbox(
                                '自动对齐', value=COORDINATOR.auto_align_enabled
                            ).props('dense').classes('text-xs text-amber-300')
                        with ui.row().classes("items-center gap-0.5"):
                            ui.button("←", on_click=lambda: _pan_2d(-0.25, 0.0)).props("flat dense size=sm").classes("px-1.5 text-slate-300")
                            ui.button("↑", on_click=lambda: _pan_2d(0.0, 0.25)).props("flat dense size=sm").classes("px-1.5 text-slate-300")
                            ui.button("↓", on_click=lambda: _pan_2d(0.0, -0.25)).props("flat dense size=sm").classes("px-1.5 text-slate-300")
                            ui.button("→", on_click=lambda: _pan_2d(0.25, 0.0)).props("flat dense size=sm").classes("px-1.5 text-slate-300")
                            ui.button("回中", on_click=_reset_pan_2d).props("outline dense size=sm color=slate-4").classes("px-2")
                            ui.button("＋", on_click=lambda: _zoom_2d(0.75)).props("flat dense size=sm").classes("px-1.5 text-cyan-300")
                            ui.button("－", on_click=lambda: _zoom_2d(1.33)).props("flat dense size=sm").classes("px-1.5 text-cyan-300")
                        ui.label('2D 平移/缩放 · 3D 拖拽旋转/滚轮缩放').classes('text-[11px] text-cyan-300/80')

                    UI["live_status_strip"] = ui.label(
                        format_live_status_summary(
                            frame="", localization_state="not_started",
                            scan_active=False, navigation_state="not_started")
                    ).classes(
                        "w-full text-[11px] leading-tight px-2 py-1 rounded "
                        "bg-slate-950/80 border border-slate-700/70 text-slate-200"
                    )

                    UI['map_image'] = ui.interactive_image(
                        _BLANK_PNG, on_mouse=on_map_click, events=['click']
                    ).classes('map-stage w-full h-[560px] mx-auto overflow-hidden cursor-crosshair')
                    UI['grid_scale_info'] = ui.label(
                        format_2d_scale_info(GRID_IMAGE_PX, 100.0)
                    ).classes(
                        'w-full text-[11px] font-mono text-cyan-200/90 leading-tight')
                    _scene_3d = Scene3DController()
                    UI["map_3d"] = _scene_3d.scene
                    UI["map_3d"].set_visibility(False)
                    UI.view().caches["scene_3d"] = _scene_3d

                    def _safe_run_javascript(code: str) -> bool:
                        if not UI.available:
                            return False
                        try:
                            client = UI.view().client
                        except Exception:
                            return False
                        if client is None or getattr(client, "_deleted", False):
                            return False
                        outbox = getattr(client, "outbox", None)
                        target_id = getattr(client, "_temporary_socket_id", None) or getattr(client, "id", None)
                        if outbox is not None and target_id is not None:
                            outbox.enqueue_message("run_javascript", {"code": code}, target_id)
                            return True
                        ui.run_javascript(code)
                        return True

                    def _map_layout_changed(event):
                        if not UI.available or not ui_callback_allowed("view-layout"):
                            return
                        only_3d, only_2d = event.value == "3D", event.value == "2D"
                        UI["map_image"].set_visibility(not only_3d)
                        img_heights = ("h-[560px]", "h-[320px]") if only_2d else ("h-[320px]", "h-[560px]")
                        UI["map_image"].classes(add=img_heights[0], remove=img_heights[1])
                        UI["map_3d"].set_visibility(not only_2d)
                        plot_heights = ("h-[560px]", "h-[320px]") if only_3d else ("h-[320px]", "h-[560px]")
                        UI["map_3d"].classes(add=plot_heights[0], remove=plot_heights[1])
                        _safe_run_javascript('requestAnimationFrame(() => window.dispatchEvent(new Event("resize")))')

                    UI["view_layout"].on_value_change(_map_layout_changed)
                    with ui.row().classes("w-full items-center gap-1.5 flex-wrap"):
                        _legend_chip("#f6f6f2", "已扫/可达")
                        _legend_chip("#b284ff", "障碍物")
                        _legend_chip("#4fefdb", "实时激光")
                        _legend_chip("#377dff", "全局路径", line=True)
                        _legend_chip("#23dcdc", "局部轨迹", line=True)

                    UI['grid_info'] = ui.label('等待地图数据…').classes(
                        'text-[11px] text-slate-400 leading-snug break-words w-full')
                    with ui.expansion('图层颜色与防撞高度说明', icon='palette').classes('w-full compact-expansion'):
                        ui.label(
                            '2D 默认极简视图：深黑=未扫区域 · 白色=已扫地面/可达区 · 亮紫=障碍物 · 青绿=实时激光 · 蓝/青线=路径\n'
                            '3D 默认实景网格：浅灰=实体地面 · 灰蓝=立体墙壁/障碍物 · 青色=实体动态障碍 · 白色=实体车身\n'
                            '辅助诊断层（默认关闭，按需勾选）：膨胀边界 · 历史轨迹 · 漏检/盲区 · 雷达范围 · 3D原始点云(可看地面/防撞/天花板)'
                        ).classes('text-[11px] text-slate-400 whitespace-pre-line p-1')

            # ==================== 右栏：分栏操作与遥测工作台 ====================
            with ui.element("div").classes("col-span-1 lg:col-span-7 min-w-0 flex flex-col gap-2.5 w-full"):
                with ui.tabs().classes("w-full console-tabs").props(
                        "dense active-color=cyan-4 indicator-color=cyan-4 align=justify") as tabs:
                    ui.tab("建图", icon="map")
                    ui.tab("定位", icon="my_location")
                    ui.tab("导航", icon="navigation")
                    ui.tab("系统与诊断", icon="hub")
                UI["task_tabs"] = tabs

                with ui.tab_panels(tabs, value="建图").classes("w-full"):
                    # ---------------- Tab 1: 建图 ----------------
                    with ui.tab_panel("建图"):
                        with _card2("① 建图模块（建图 + bag 录制）"):
                            with ui.row().classes("w-full items-center gap-2 flex-wrap"):
                                UI['offline_map_start'] = ui.button(
                                    '启动建图', on_click=lambda: guarded_lifecycle_start_slam('mapping')
                                ).props('color=positive dense')
                                ui.button('结束建图并保存', on_click=guarded_stop_desk)\
                                    .props('outline dense color=positive')
                                UI['map_record_bag'] = ui.checkbox(
                                    '同步录包', value=False
                                ).props('dense').classes('text-xs text-slate-300')
                                UI['backend_help'] = ui.label('').classes('text-xs text-cyan-200 ml-auto')
                            with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-4 gap-2 w-full status-grid"):
                                UI["life_map"] = _kv("生命周期")
                                UI["map_session"] = _kv("建图会话")
                                UI["map_bag"] = _kv("同步录包")
                                UI["map_cloud_pts"] = _kv("地图点数")
                            with ui.expansion("建图路径与详情", icon="tune").classes("w-full compact-expansion"):
                                UI["map_save_dir"] = ui.input(
                                    "当前后端输出路径", value=(DEFAULT_FAST_LIO_MAP if UI["slam_backend"].value == BACKEND_FAST_LIO else str(SLAM_MAPS_DIR))
                                ).props("outlined dense readonly").classes("w-full")
                                UI["fast_lio_map"] = UI["map_save_dir"]
                                _lbl("详细建图状态", "text-xs font-semibold text-slate-300")
                                with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-3 gap-2 w-full p-2"):
                                    UI["map_desk"] = _kv("建图进程")
                                    UI["map_dir"] = _kv("保存目录")
                                    UI["map_pts"] = _kv("累计点云")
                                    UI["map_rviz"] = _kv("RViz")
                                    UI["m_fresh"] = _kv("建图输入")
                                    UI["in_cloud_age"] = _kv("点云年龄")
                            UI["svc_result"] = ui.label("最近操作：—").classes(
                                "w-full text-[11px] font-mono text-slate-400 whitespace-pre-wrap break-all max-h-16 overflow-auto")

                    # ---------------- Tab 3: 定位 ----------------
                    with ui.tab_panel("定位"):
                        with _card2("位姿与离线地图定位"):
                            with ui.row().classes("w-full items-center gap-2 flex-wrap"):
                                UI['loc_workflow'] = ui.label('').classes('text-xs text-amber-300 grow min-w-0')
                                UI['set_initialpose_direct'] = ui.button(
                                    "设初始位姿", on_click=lambda: toggle_map_interaction('initialpose')
                                ).props("outline dense size=sm color=cyan-4")
                            with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-3 gap-2 w-full status-grid"):
                                UI["life_loc"] = _kv("生命周期")
                                UI["loc_session"] = _kv("定位会话")
                                UI["loc_match"] = _kv("收敛状态")
                                UI["loc_pose"] = _kv("当前位姿")
                                UI["l_fresh"] = _kv("数据新鲜度")
                                UI["loc_rviz"] = _kv("RViz")
                            UI["loc_track_result"] = _kv("跟踪切换反馈")

                            with ui.column().classes("w-full gap-2 sub-panel p-2.5"):
                                with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                    UI["map_path"] = ui.select(
                                        saved_map_options, label="统一定位地图（最新保存优先）",
                                        value=selected_map_path,
                                    ).props(
                                        "outlined dense use-input input-debounce=0 new-value-mode=add-unique"
                                    ).classes("grow min-w-[220px]")
                                    UI['offline_loc_start'] = ui.button(
                                        '启动定位', on_click=lambda: guarded_lifecycle_start_slam('loc')
                                    ).props('color=positive dense')
                                    UI['slam_stop'] = ui.button(
                                        '停止定位', on_click=guarded_stop_desk
                                    ).props('outline dense color=negative')
                                    UI['map_reload'] = UI['loc_map_action'] = ui.button(
                                        "切换 / 重载地图", on_click=guarded_apply_map_path
                                    ).props("outline dense")
                                with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                    ui.button("自动重定位", on_click=_on_auto_reloc_click).props("outline dense color=secondary")
                                    ui.button("进入跟踪", on_click=request_enter_tracking).props("color=positive dense")
                                    UI["auto_reloc_on"] = ui.checkbox("加载后自动重定位", value=True).props("dense")

                            with ui.element("div").classes("grid grid-cols-3 gap-2 w-full status-grid"):
                                UI["loc_health_overlap"] = _kv("重合率")
                                UI["loc_health_rmse"] = _kv("RMSE")
                                UI["loc_health_hint"] = _kv("漂移健康提示")

                            with ui.expansion("高级手动干预", icon="engineering").classes("w-full compact-expansion"):
                                UI["mg_skip_rsp"] = ui.checkbox(
                                    "底盘独占 RSP", value=True
                                ).props("dense").classes("text-xs text-slate-300")
                                with ui.row().classes("w-full gap-2 items-center flex-wrap p-2"):
                                    UI["ip_x"] = ui.number("初始 x[m]", value=0.0, format="%.2f").props("outlined dense").classes("w-24")
                                    UI["ip_y"] = ui.number("初始 y[m]", value=0.0, format="%.2f").props("outlined dense").classes("w-24")
                                    UI["ip_yaw"] = ui.number("yaw[deg]", value=0.0, format="%.1f").props("outlined dense").classes("w-24")
                                    UI["ip_frame"] = ui.input("坐标系", value=COORDINATOR.initialpose_frame).props("outlined dense").classes("w-24")
                                    ui.button("发送初始位姿", on_click=send_initialpose).props("outline dense color=primary")
                                with ui.row().classes("w-full gap-2 items-center p-2 flex-wrap"):
                                    UI['loc_bag_path'] = ui.input('bag 目录或 metadata.yaml').props('outlined dense').classes('grow min-w-[220px]')
                                    ui.button('bag 只读核验', on_click=inspect_selected_bag).props('outline dense')
                                    UI['loc_bag_result'] = ui.label('未选择历史记录，不影响在线定位。').classes('text-[11px] text-slate-400 w-full break-all')

                            with ui.expansion("高级定位状态", icon="tune").classes(
                                    "w-full compact-expansion"):
                                with ui.column().classes("w-full gap-2 p-2"):
                                    with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-4 gap-2 w-full"):
                                        UI["loc_desk"] = _kv("定位进程")
                                        UI["loc_map_loaded"] = _kv("地图加载")
                                        UI["loc_reloc"] = _kv("重定位")
                                        UI["loc_fitness"] = _kv("匹配误差")
                                        UI["loc_pose_age"] = _kv("位姿年龄")
                                        UI["loc_map_pts"] = _kv("地图点数")
                                        UI["loc_ground"] = _kv("地面 z")
                                        UI["tf_check"] = _kv("TF")
                                        UI["loc_pcd_match"] = _kv("PCD 一致性")
                                        UI["loc_status"] = _kv("loc_status")
                                        UI["ip_result"] = _kv("初始位姿")
                                        UI["loc_svc_result"] = _kv("服务结果")
                                    UI["loc_map_path"] = _kv("地图路径")

                    # ---------------- Tab 4: 导航 ----------------
                    with ui.tab_panel("导航"):
                        with ui.column().classes("w-full gap-2.5"):
                            with _card2("③ 导航模块"):
                                # 主流程：生命周期、模式与限速常驻；低频恢复策略折叠。
                                with ui.row().classes("w-full items-center gap-2 flex-wrap"):
                                    UI['nav_start'] = ui.button(
                                        "启动导航", on_click=lambda: guarded_navigation_action("start")
                                    ).props("color=primary dense")
                                    UI['nav_stop'] = ui.button(
                                        "停止导航", on_click=lambda: guarded_navigation_action("stop")
                                    ).props("outline dense color=primary")
                                    UI['navigation_mode'] = ui.select(
                                        ['地图选点移动', '地图巡航路线', '手动记录路线'], value=TASK_STATE.mode,
                                        on_change=lambda e: change_navigation_mode(e.value), label='任务模式'
                                    ).props('outlined dense').classes('w-44')
                                    UI["slow_speed"] = ui.number(
                                        "限速[m/s]", value=0.4, format="%.2f", min=0.01, max=1.0
                                    ).props("outlined dense").classes("w-24")
                                    ui.button("应用限速", on_click=apply_navigation_speed).props("outline dense size=sm")

                                # 核心状态指标卡（6宫格对齐）
                                with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-3 xl:grid-cols-6 gap-2 w-full status-grid"):
                                    UI["life_nav"] = _kv("生命周期")
                                    UI["nav_ready"] = _kv("导航就绪")
                                    UI["nav_gate"] = _kv("目标门控")
                                    UI["nav_global_plan"] = _kv("全局路径")
                                    UI["nav_feasibility"] = _kv("可行性审查")
                                    UI["nav_blockers"] = _kv("阻塞项")

                                # 双栏主操作台：左栏地图/地面基准，右栏目标下发与闭环行驶
                                with ui.element("div").classes("grid grid-cols-1 xl:grid-cols-2 gap-2.5 w-full items-stretch"):
                                    with ui.column().classes("sub-panel p-2.5 gap-2 w-full justify-between"):
                                        _lbl("地图基准与规划包络（跟踪后自动同步 PCD 与地面）", "text-xs font-semibold text-slate-200")
                                        with ui.row().classes("w-full gap-1.5 items-center no-wrap"):
                                            UI["nav_pcd"] = ui.input(
                                                "导航 PCD",
                                                value=(DEFAULT_MAP_PATH if os.path.isfile(DEFAULT_MAP_PATH) else "")
                                            ).props("outlined dense").classes("grow min-w-0")
                                        with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                            UI["nav_ground_z"] = ui.number(
                                                "地面 z[m]", value=DEFAULT_NAV_GROUND, format="%.2f"
                                            ).props("outlined dense").classes("w-24")
                                            UI["planning_model"] = ui.select(
                                                {"urdf": "URDF 足迹", "double_cylinder": "双圆柱"},
                                                value="urdf", label="包络模型"
                                            ).props("outlined dense").classes("grow min-w-[120px]")
                                            UI['slow_cbf'] = ui.checkbox('CBF', value=False).props('dense').classes('hidden')

                                    with ui.column().classes("sub-panel p-2.5 gap-2 w-full justify-between").bind_visibility_from(
                                            UI['navigation_mode'], 'value', backward=lambda v: v == '地图选点移动'):
                                        _lbl("目标规划与闭环执行（规划后手动授权行驶）", "text-xs font-semibold text-cyan-300")
                                        with ui.row().classes("w-full gap-1.5 items-center flex-wrap"):
                                            ui.button("地图设目标点", on_click=lambda: toggle_map_interaction('nav_goal'))\
                                                .props("outline dense color=cyan-4")
                                            UI["goal_x"] = ui.number("目标 x", value=0.0, format="%.2f").props("outlined dense").classes("w-20")
                                            UI["goal_y"] = ui.number("目标 y", value=0.0, format="%.2f").props("outlined dense").classes("w-20")
                                            UI["goal_yaw"] = ui.number("朝向°", value=0.0, format="%.1f").props("outlined dense").classes("w-20")
                                            UI["goal_yaw_on"] = ui.checkbox(
                                                "指定朝向", value=False, on_change=lambda e: _goal_yaw_mode(e.value)
                                            ).props("dense").classes("text-xs")
                                            UI["goal_yaw"].enabled = False
                                            ui.button("发送目标", icon="send", on_click=send_goal)\
                                                .props("color=primary dense").classes("ml-auto")
                                            ui.button("取消目标", on_click=cancel_navigation_goal)\
                                                .props("outline dense color=negative")
                                        with ui.row().classes("w-full gap-1.5 items-center flex-wrap"):
                                            UI["drive_button"] = ui.button(
                                                "启动行驶", on_click=start_navigation_motion
                                            ).props("color=negative dense")
                                            ui.button("暂停", on_click=pause_navigation_motion).props("outline dense size=sm")
                                            ui.button("继续", on_click=resume_navigation_motion).props("outline dense size=sm")
                                            ui.button("停车", on_click=stop_navigation_motion).props("outline dense size=sm")

                                with ui.expansion("多点巡航路线", icon="route").classes("w-full compact-expansion"):
                                    build_teaching_panel()

                                # 执行反馈四联栅格（告别竖向长条堆叠）
                                with ui.element("div").classes("grid grid-cols-1 sm:grid-cols-2 xl:grid-cols-4 gap-2 w-full status-grid"):
                                    UI["drive_ready"] = _kv("行驶准入")
                                    UI["goal_result"] = _kv("规划反馈")
                                    UI["slow_status"] = _kv("控制器状态")
                                    UI["motion_result"] = _kv("执行结果")

                            # 紧凑八阶段流程卡
                            with _card2("运行流程（点击阶段展开证据）"):
                                UI['run_flow_html'] = ui.html(_run_flow_html(), sanitize=False).classes('w-full')

                            # 低频调参与高级诊断统一折叠收纳
                            with ui.expansion("高级导航设置与恢复策略", icon="published_with_changes").classes("w-full compact-expansion"):
                                with ui.column().classes("w-full gap-2 p-2"):
                                    with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                        UI["rec_local"] = ui.number("局部绕行次数", value=15, min=1, max=50, format="%d").props("outlined dense").classes("w-28")
                                        UI["rec_global"] = ui.number("全局重规划次数", value=5, min=1, max=20, format="%d").props("outlined dense").classes("w-32")
                                        UI["rec_wait"] = ui.number("等待超时[s]", value=0, min=0, max=600, format="%.0f").props("outlined dense").classes("w-28")
                                        ui.button("应用", on_click=_apply_recovery).props("outline dense")
                                        ui.button("继续任务", on_click=_resume_recovery).props("outline dense color=positive")
                                    UI["rec_status"] = ui.label("恢复策略：未触发").classes("text-xs text-slate-400")

                            with ui.expansion("高级导航状态", icon="tune").classes("w-full compact-expansion"):
                                with ui.column().classes("w-full gap-2 p-2"):
                                    with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-3 gap-2 w-full"):
                                        UI["nav_plan"] = _kv("局部规划状态")
                                        UI["nav_pose"] = _kv("导航位姿")
                                        UI["n_fresh"] = _kv("导航输入")
                                        UI["nav_rviz"] = _kv("导航 RViz")
                                        UI["nav_pcd_match"] = _kv("PCD 一致性")
                                        UI["nav_ground_match"] = _kv("地面一致性")
                                    UI["nav_start_summary"] = ui.label("导航生命周期：尚未操作").classes(
                                        "text-xs whitespace-pre-wrap break-all w-full text-slate-300")
                                    UI["nav_result"] = _kv("导航操作输出")

                    # ---------------- Tab 4: 系统与诊断 ----------------
                    with ui.tab_panel("系统与诊断"):
                        with ui.column().classes("w-full gap-2.5"):
                            build_data_chain_panel()
                            with ui.expansion("参数管理与一键标定", icon="tune").classes("w-full compact-expansion"):
                                from param_manager import options as _pm_options
                                _pm_opts = _pm_options()
                                _pm_first = next(iter(_pm_opts))
                                with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                    UI["pm_select"] = ui.select(
                                        _pm_opts, value=_pm_first, label="参数项",
                                        on_change=lambda e: _pm_select(e.value)
                                    ).classes("grow min-w-[260px]").props("outlined dense")
                                    UI["pm_value"] = ui.input("设定值").classes("w-32").props("outlined dense")
                                    ui.button("读取", on_click=_pm_read).props("outline dense")
                                    ui.button("应用", on_click=_pm_apply).props("color=primary dense")
                                UI["pm_desc"] = ui.label(_pm_text(_pm_first)).classes("text-xs text-slate-300 whitespace-pre-line sub-panel p-2 w-full")
                                UI["pm_result"] = ui.label("").classes("text-xs text-cyan-300")
                                _lbl("标有“重启”的参数写入后需重启对应导航节点生效。", "text-[11px] text-amber-400")

                            with ui.expansion("一键标定详情", icon="straighten").classes("w-full compact-expansion"):
                                with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                    ui.button("一键标定", icon="straighten", on_click=run_geometry_calibration).props("color=primary dense")
                                    UI["cal_status"] = ui.label(
                                        "采集 footprint / body z / 地面证据，不自动改写安全参数"
                                    ).classes("text-xs text-slate-400")
                                UI["cal_result"] = ui.label("").classes("text-[11px] font-mono whitespace-pre-wrap w-full")

                    # 同一任务页的第二个自包含面板，名称与 tab 对齐。
                    with ui.tab_panel("系统与诊断"):
                        with ui.expansion("节点普查与停止工具", icon="hub").classes("w-full compact-expansion"):
                            with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                UI["node_category"] = ui.select(
                                    ["全部", *NODE_CATEGORIES], value="全部", label="功能分类",
                                    on_change=lambda _: refresh_health()
                                ).props("dense outlined").classes("w-44")
                                UI["node_search"] = ui.input(
                                    "搜索节点 / 进程 / 话题", on_change=lambda _: refresh_health()
                                ).props("dense outlined clearable").classes("grow min-w-[180px]")
                                ui.button("刷新", icon="refresh", on_click=refresh_census_now).props("outline dense")
                            UI["node_category_summary"] = ui.label("等待节点普查…").classes("text-[11px] text-slate-400")
                            with ui.element("div").classes("grid grid-cols-2 sm:grid-cols-4 gap-2 w-full status-grid"):
                                UI["health_count"] = _kv("在线节点")
                                UI["health_dup"] = _kv("重名检查")
                                UI["proc_nodes"] = _kv("SLAM在位")
                                UI["proc_procs"] = _kv("GUI托管")
                            UI["dup_banner"] = _kv("图健康提示")
                            UI["health_nodes"] = ui.table(columns=[
                                {"name": key, "label": label, "field": key, "align": "left", "sortable": True}
                                for key, label in (
                                    ("category", "分类"), ("name", "节点"), ("role", "职责"),
                                    ("count", "同名"), ("state", "状态"),
                                    ("owner", "宿主进程"), ("management", "管理入口"),
                                    ("topics", "关键发布"))], rows=[], row_key="name", pagination=8)\
                                .props("dense flat bordered wrap-cells").classes("w-full text-xs")
                            UI["node_detail_select"] = ui.select(
                                [], label="选择节点查看发布/订阅接口或填入停止计划", on_change=select_node_detail
                            ).props("dense outlined clearable use-input").classes("w-full")
                            UI["node_detail"] = ui.label("选择节点查看发布/订阅接口。")\
                                .classes("text-[11px] font-mono whitespace-pre-wrap max-h-40 overflow-auto w-full sub-panel p-2")
                            with ui.expansion("关键话题发布者", icon="hub").classes("w-full compact-expansion"):
                                UI["health_topics"] = ui.table(columns=[
                                    {"name": key, "label": label, "field": key, "align": "left"}
                                    for key, label in (("topic", "话题"), ("n", "发布数"),
                                                       ("state", "状态"), ("pubs", "发布节点"))],
                                    rows=[], row_key="topic", pagination=8).props("dense flat wrap-cells").classes("w-full text-xs")
                            with ui.expansion("节点停止工具", icon="power_settings_new").classes("w-full compact-expansion"):
                                with ui.column().classes("w-full gap-2 p-2"):
                                    UI["orphan_result"] = _kv("孤儿进程")
                                    with ui.row().classes("w-full gap-2 items-center flex-wrap"):
                                        UI["kill_target"] = ui.input("目标节点名").props("outlined dense").classes("grow")
                                        UI["kill_external_nodes"] = ui.checkbox("允许操作外部进程").props("dense").classes("text-xs")
                                        ui.button("查看计划", on_click=show_kill_plan).props("outline dense")
                                        ui.button("执行停止", on_click=kill_selected).props("color=negative dense")
                                    UI["kill_result"] = _kv("停止结果")
                            with ui.expansion("完整诊断信息", icon="monitor_heart").classes("w-full compact-expansion"):
                                with ui.column().classes("w-full gap-2 p-2"):
                                    UI["diag_topics"] = _kv("话题年龄")
                                    UI["diag_nodes"] = _kv("节点汇总")
                                    UI["ds_table"] = _kv("数据源普查")
                                    with ui.element("div").classes("hidden"):
                                        UI["chart_info"] = _kv("图表信息")
                                        UI["chart"] = _kv("图表")
                                        UI["life_slam_note"] = _kv("生命周期说明")
                                        UI["viz_ws"] = _kv("工作空间")
                                    with ui.expansion("Foxglove 桥", icon="sensors").classes("w-full compact-expansion"):
                                        ui.button("启动 Foxglove 桥", on_click=start_bridge).props("outline dense size=sm")
                                        ui.button("停止 Foxglove 桥", on_click=stop_bridge).props("outline dense size=sm")
                                        UI["viz_bridge_status"] = _kv("Foxglove 桥")
                                        UI["viz_rviz_status"] = _kv("RViz 状态")

        # 全局日志是地图与四个任务页共享的持久视口，位于两栏工作区之外。
        with ui.expansion("运行日志", icon="terminal", value=True).classes(
                "w-full compact-expansion mt-3"):
            with ui.row().classes("w-full justify-end px-2 pt-1"):
                ui.button("清空日志", icon="delete_sweep",
                          on_click=lambda: UI["log"].clear()).props("flat dense size=sm")
            UI["log"] = ui.log(max_lines=300).classes(
                "w-full h-[180px] text-[11px] font-mono bg-slate-950/80 rounded p-1.5")

    UI['auto_align_on'].on_value_change(lambda e: COORDINATOR.set_auto_align(bool(e.value)))
    UI['ip_frame'].on_value_change(lambda e: COORDINATOR.set_initialpose_frame(str(e.value or 'map')))
    for key in ('map_path', 'nav_pcd'):
        UI[key].on_value_change(lambda e: COORDINATOR.set_fallback_map_path(str(e.value or '')))

    client = UI.view().client
    view_id = client.id
    client.on_delete(lambda: _diagnostic_views.discard(view_id))

    def tab_changed(e):
        if e.value == '定位':
            _refresh_saved_map_selector()
        if e.value == '系统与诊断':
            _diagnostic_views.add(view_id)
            WORKER.force_census()
            refresh_chain()
            refresh_health()
        else:
            _diagnostic_views.discard(view_id)

    UI['task_tabs'].on_value_change(tab_changed)
    refresh_backend_descriptions()

def build_page() -> None:
    client=ui.context.client
    view=UI.attach(client)
    client.on_delete(lambda: UI.release(view))
    build_console_page()
    # Element timers belong to this page and are cancelled on deletion. The
    # process-wide worker and owned ROS nodes survive browser reconnects.
    for interval,callback in ((1.,refresh_console),(2.,refresh_panels),(2.,refresh_chain),
                              (3.,refresh_health),(1.,draw_grid),(1.,draw_3d),
                              (.20,tick_3d_pose),(1.,drain_logs)):
        view.timers.append(ui.timer(interval,callback))

_SHUTDOWN_DONE = False

def _shutdown_app() -> None:
    global _SHUTDOWN_DONE, _PRESERVE_SHUTDOWN_SAVE_FAIL
    if _SHUTDOWN_DONE:
        return
    _SHUTDOWN_DONE = True
    COORDINATOR.stop()
    PERF_LOGGER.close()
    with STATE.lock:
        mode = PROCS.desk_mode
        session = str(STATE.mapping.get("session", "")).lower()
        saved_xy = STATE.pose[:2] if STATE.pose else None
        saved_body_z = STATE.pose_z
    if mode == "mapping" and session == "mapping" and PROCS.running("desk"):
        # 与交互路径 _close_mapping_session 对齐：同样是 60 s 保存超时。
        ok, text = PROCS.deactivate_mapping(timeout=60)
    elif mode == "fast_lio_mapping" and PROCS.running("desk"):
        ok, text = PROCS.save_fast_lio_map(timeout=60)
    else:
        ok, text = None, ""
    if ok is not None:
        push_log("ok" if ok else "err",
                 "退出前建图 PCD 已保存" if ok else
                 "退出前建图 PCD 保存失败：" + text[-1200:])
        if ok:
            try:
                if mode == "fast_lio_mapping":
                    _finalize_saved_map_pcd(
                        getattr(PROCS, "fast_lio_map_path", "") or DEFAULT_FAST_LIO_MAP,
                        saved_xy, saved_body_z, slam_tracking_frame="imu_link",
                        archive_dir=Path(SLAM_MAPS_DIR), archive_prefix="fast_lio", clean_pcd=True)
                else:
                    _finalize_vendor_map(text, saved_xy, saved_body_z)
            except Exception as exc:
                push_log("warn", f"退出前地图后处理失败：{exc}")
        if not ok and PROCS.running("desk"):
            # 保存失败/超时且 desk 仍在运行：服务端可能还在写盘。保留 desk
            # 以及本会话可选的 bag，
            # 并置位标志禁止 atexit 兜底把它们杀掉；只清理与保存无关的进程。
            # 注意：desk 由看门狗 desk_guard 监护（GUI 退出 0.5 s 内会 SIGINT 整组），
            # 仅靠置位本标志不够——必须写一个保留标记让看门狗在 GUI 退出后跳过清理，
            # 否则“保留”会在 GUI 进程消失的瞬间被看门狗打掉。
            _PRESERVE_SHUTDOWN_SAVE_FAIL = True
            desk_pgid = None
            try:
                with PROCS.lock:
                    item = PROCS.procs.get("desk") or {}
                    item_proc = item.get("proc")
                    if item_proc is not None:
                        try:
                            desk_pgid = os.getpgid(item_proc.pid)
                        except (ProcessLookupError, OSError):
                            desk_pgid = item.get("pgid")
            except (AttributeError, OSError):
                desk_pgid = None
            try:
                with open(f"/tmp/n01_desk_preserve_{os.getpid()}.flag", "w",
                          encoding="utf-8") as fh:
                    fh.write(f"pgid={desk_pgid}\n保存前 GUI 退出，desk 组保留待重试")
            except OSError:
                pass
            PROCS.stop("execution")
            PROCS.stop("rviz")
            PROCS.stop("nav_rviz")
            PROCS.stop("foxglove")
            nav_ok, nav_out = LIFECYCLE.shutdown_navigation_only()
            push_log("ok" if nav_ok else "warn",
                     "导航栈已停止（建图 desk 与可选录包保留）" if nav_ok else
                     "导航栈停止有告警：" + nav_out[-1200:])
            pgid_txt = f"进程组 pgid={desk_pgid}；" if desk_pgid else ""
            bag_note = ("同步录包会收到 SIGINT 并正常收尾。" if PROCS.running("bag")
                        else "本会话未启用同步录包。")
            push_log("warn", "建图 desk 已保留（看门狗只对标记内 pgid 跳过清理）。" + pgid_txt +
                             bag_note +
                             "请回持久终端手动重试保存地图，"
                             "确认 PCD 完整后手动停止该进程组")
            WORKER.stop(timeout=8.0)
            return
    PROCS.stop("execution")
    PROCS.stop("bag")
    ok, output = LIFECYCLE.shutdown()
    push_log("ok" if ok else "err",
             "统一生命周期退出清理完成" if ok else
             "统一生命周期退出清理失败：" + output[-2000:])
    WORKER.stop(timeout=8.0)

def main() -> None:
    try:
        if (os.cpu_count() or 1) >= 8:
            cpus = set()
            for part in (os.environ.get("N01_GUI_CPU_SET") or "7").split(","):
                start, sep, end = part.partition("-")
                cpus.update(range(int(start), int(end if sep else start) + 1))
            os.sched_setaffinity(0, cpus)
    except (AttributeError, OSError, ValueError, OverflowError):
        pass
    # 清理上次运行可能残留的保留标记（PID 复用时会误触发看门狗跳过清理）
    try:
        os.remove(f"/tmp/n01_desk_preserve_{os.getpid()}.flag")
    except OSError:
        pass
    atexit.register(_shutdown_app)
    app.on_shutdown(_shutdown_app)
    ui.page('/')(build_page)
    WORKER.start()
    COORDINATOR.start(_backend_coordinator_step)
    host = os.environ.get("SLAM_GUI_HOST", "0.0.0.0")
    port = int(os.environ.get("SLAM_GUI_PORT", "8123"))
    ament = os.environ.get("AMENT_PREFIX_PATH", "")
    src_ok = _ENV_OK and _has_rosk_prefix()
    push_log("info" if src_ok else "warn",
             f"环境检查: 新树={_has_rosk_prefix()} "
             f"lite消息可用={_ENV_OK}（每次新 shell 都要 source {ROSK}/setup_runtime.sh）")
    push_log("info", f"GUI 启动: http://{host}:{port}  (Ctrl+C 退出)")
    ui.run(host=host, port=port, title="N-01 SLAM + Navigation 控制台", show=False,
           reload=False, dark=True, uvicorn_logging_level="warning",
           binding_refresh_interval=0.25, reconnect_timeout=15.0)

if __name__ == "__main__":
    main()
