"""Process-wide ROS 2 transport and worker callbacks."""

import asyncio
import json
import math
import os
import queue
import threading
import time
import uuid
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import numpy as np

from gui_config import (
    CENSUS_TOPICS, GLOBAL_PATH_TOPIC, GOAL_TOPIC, INITIAL_POSE_TOPIC,
    LOCAL_PATH_TOPIC, LOC_NODE, LOC_SRV_DESC, MAP_NODE, MAP_SRV_DESC, ROSK,
)
from gui_process_census import _abs_name, _fmt_proc, _node_hints, _ps_snapshot, host_procs
from gui_state import walk
from render_policy import path_visual_key
from robot_projection import RobotProjection

# 甲方 lite 消息类型（依赖 setup_runtime.sh 的环境）
# ---------------------------------------------------------------------------
_ENV_OK = False
_ENV_REASON = ""
_LOC_MSG = None
_MAP_MSG = None
try:
    from hivecore_slam3d_lite_localization.msg import LocStatus as _LOC_MSG  # noqa: F401
    from hivecore_slam3d_lite_mapping.msg import MappingStatus as _MAP_MSG  # noqa: F401
    _ENV_OK = True
except Exception as exc:  # noqa: BLE001
    _ENV_REASON = f"{type(exc).__name__}: {exc}"

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, PolygonStamped, Vector3Stamped
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2, JointState
from std_msgs.msg import Bool, String, Float64
from std_srvs.srv import Trigger


@dataclass(frozen=True)
class RosBridgeRuntime:
    """Resolve shared objects at callback time, including after module reloads."""

    get_state: Callable[[], Any]
    get_procs: Callable[[], Any]
    get_task_state: Callable[[], Any]
    push_log: Callable[[str, str], None]
    publish_motion_events: Callable[[list], None]
    effective_session_mode: Callable[[], str]
    diagnostics_tab_active: Callable[[], bool]
    perf_logger: Callable[[], Any]
    pc2_to_xyz: Callable[[PointCloud2], np.ndarray | None]
    node_kill_plan: Callable[..., Any]
    description_cache: Callable[[], Path]
    node_prefix: str


_runtime: RosBridgeRuntime


def configure_ros_bridge(runtime: RosBridgeRuntime) -> None:
    global _runtime
    _runtime = runtime


class RosWorker:
    def __init__(self) -> None:
        self.stop_flag = threading.Event()
        self.node: Node | None = None
        self.thread: threading.Thread | None = None
        self.pending_calls: list = []      # (name, fut, cb, desc, t0)
        self.svc_wait: deque = deque()     # (kind, client, desc, cb, t0)
        self.srv_clients: dict = {}
        self.param_clients: dict = {}
        self.param_set_clients: dict = {}
        self.param_next = 0.0
        self.last_node_check = 0.0
        self.last_census = 0.0
        self.last_dup_sig: tuple = ()
        self.last_orphan_sig: tuple = ()
        self.pose_pub = None
        self.goal_pub = None
        self.executor = None
        self._owns_context = False
        # Event is authoritative across module aliases; state.ros_ready is
        # mirrored for the page and diagnostics.
        self.connected = threading.Event()
        self.started_monotonic = 0.0
        self._callback_seq = 0
        self._state_callback_last: dict[str, float] = {}
        self._state_callback_pending: dict[str, tuple[object, object, float]] = {}

    # ---- 外部 API ----
    def start(self) -> None:
        # Process-wide singleton makes start() idempotent across module reloads.
        state = _runtime.get_state()
        if self.thread is not None and self.thread.is_alive():
            connected_event = getattr(self, "connected", None)
            if connected_event is not None and connected_event.is_set():
                _runtime.push_log("info", "ROS worker 已运行且已连接；复用当前唯一 worker")
                return
            # Never start a second executor while an older worker is alive.
            # But do not silently treat an unconnected live thread as success.
            elapsed = (time.monotonic() - self.started_monotonic
                       if self.started_monotonic else 0.0)
            msg = ("检测到旧版/未完成初始化的 ROS Worker 仍在运行；"
                   f"已运行 {elapsed:.1f}s，不能安全创建第二个 Worker。"
                   "请完全退出旧应用进程后重新启动。")
            with state.lock:
                state.ros_ready = False
                state.ros_error = msg
            _runtime.push_log("err", msg)
            return
        stale = [t for t in threading.enumerate()
                 if t.name in ("ros-worker", "n01-ros-worker")
                 and t.is_alive() and t is not self.thread]
        if stale:
            msg = (f"检测到 {len(stale)} 个无法归属到全局管理器的 ROS worker 线程；"
                   "为避免重复订阅和 executor 竞争，拒绝创建第二个 worker。"
                   "请完全退出应用解释器后重新启动。")
            with state.lock:
                state.ros_error = msg
                state.ros_ready = False
            _runtime.push_log("err", msg)
            return
        self.stop_flag.clear()
        self.connected.clear()
        self.started_monotonic = time.monotonic()
        with state.lock:
            state.ros_ready = False
            state.ros_error = ""
        self.thread = threading.Thread(target=self._run, name="ros-worker", daemon=True)
        self.thread.start()

    def stop(self, timeout: float = 5.0) -> bool:
        self.stop_flag.set()
        thread = self.thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=max(0.1, timeout))
        alive = bool(thread and thread.is_alive())
        if not alive:
            self.connected.clear()
        if alive:
            _runtime.push_log("warn", f"ROS worker 在 {timeout:.1f}s 内未完成退出")
        return not alive

    def call_service(self, name: str, desc: str, cb) -> None:
        state = _runtime.get_state()
        state.cmdq.put(("svc", name, desc, cb))

    def request_initialpose(self, x: float, y: float, yaw: float, frame: str) -> None:
        state = _runtime.get_state()
        with state.lock:
            state.pending_initialpose = {"x": x, "y": y, "yaw": yaw, "frame": frame}
        _runtime.push_log("info", f"排队发布 /initialpose  x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.1f}° frame={frame}")

    def hold_route_motion(self):
        self.set_route_enabled(False)

    def set_route_enabled(self, enabled):
        publisher=getattr(self,'route_enable_pub',None)
        if publisher is None:raise RuntimeError('ROS连接未就绪，不能确认等待期间停驶')
        publisher.publish(Bool(data=bool(enabled)))

    def set_speed_limit(self, speed: float) -> None:
        publisher=getattr(self,'speed_limit_pub',None)
        if publisher is None:raise RuntimeError('ROS连接未就绪，不能调整速度')
        publisher.publish(Float64(data=float(speed)))

    def set_navigation_pause(self, paused: bool) -> None:
        publisher=getattr(self,'pause_pub',None)
        if publisher is None:raise RuntimeError('ROS连接未就绪，不能暂停/恢复')
        publisher.publish(Bool(data=bool(paused)))

    def request_goal(self, x: float, y: float, yaw: float, frame: str = "map") -> None:
        state = _runtime.get_state()
        with state.lock:
            state.clear_task_display()
            state.pending_goal = {"x": x, "y": y, "yaw": yaw, "frame": frame}
            state.plan_pending = True
            state.plan_goal_ns = time.time_ns()
            state.pending_goal["goal_id"]=state.plan_goal_ns
            state.goal_seq += 1
            state.navigation_task.begin_goal(state.goal_seq)
            state.plan_success_ns = 0
            state.plan_success_stamp_ns = 0
            state.goal_target = (float(x), float(y))
            state.goal_failed = False
            state.plan_goal_distance = None
            state.global_pending = True
            state.global_success_ns = 0
            state.global_goal_distance = None
            # clear_task_display() already removed old task paths.
        _runtime.push_log("info", f"排队发布 /move_base_simple/goal  x={x:.2f} y={y:.2f} "
                         f"yaw={math.degrees(yaw):.1f}° frame={frame}；"
                         "等待该目标的新路径")

    # ---- 线程主体 ----
    def _run(self) -> None:
        """Top-level worker guard: never leave the worker in an endless starting state."""
        state = _runtime.get_state()
        try:
            self._run_impl()
        except BaseException as exc:  # noqa: BLE001 - worker boundary must report all failures
            if isinstance(exc, asyncio.CancelledError):
                msg = "ROS Worker 任务已取消"
                level = "warn"
            else:
                msg = f"ROS Worker 异常退出：{type(exc).__name__}: {exc}"
                level = "err"
            self.connected.clear()
            with state.lock:
                state.ros_ready = False
                state.ros_error = msg
            _runtime.push_log(level, msg)
            # Best-effort cleanup for failures during node/executor initialization or spin.
            try:
                if self.executor is not None:
                    if self.node is not None:
                        self.executor.remove_node(self.node)
                    self.executor.shutdown(timeout_sec=1.0)
            except Exception as cleanup_exc:  # noqa: BLE001
                _runtime.push_log("warn", f"ROS executor 清理异常：{cleanup_exc}")
            try:
                if self.node is not None:
                    self.node.destroy_node()
            except Exception as cleanup_exc:  # noqa: BLE001
                _runtime.push_log("warn", f"ROS node 清理异常：{cleanup_exc}")
            finally:
                self.node = None
                self.executor = None
                if self._owns_context:
                    try:
                        if rclpy.ok():
                            rclpy.shutdown()
                    except Exception as cleanup_exc:  # noqa: BLE001
                        _runtime.push_log("warn", f"rclpy Context 清理异常：{cleanup_exc}")
                    self._owns_context = False
        finally:
            self.connected.clear()
            # A normal return without ROS readiness is also surfaced explicitly.
            with state.lock:
                if not state.ros_ready and not state.ros_error:
                    state.ros_error = "ROS Worker 已退出，但未建立有效 ROS 连接；请查看运行日志。"

    @staticmethod
    def _can_write_dir(d: str) -> bool:
        try:
            os.makedirs(d, exist_ok=True)
            probe = os.path.join(d, f".wtest_{os.getpid()}_{time.monotonic_ns()}")
            with open(probe, "w") as fh:
                fh.write("x")
            os.unlink(probe)
            return True
        except OSError:
            return False

    def _ensure_log_dir_writable(self) -> None:
        """rclpy.init 会在 $ROS_LOG_DIR（默认 ~/.ros/log）建日志文件。
        只读根分区 / 权限不足时 init 会直接抛 'Read-only file system'，
        这里提前检测并切到应用目录下的可写位置。"""
        current = os.environ.get("ROS_LOG_DIR") or os.path.expanduser("~/.ros/log")
        if self._can_write_dir(current):
            return
        fallback = os.path.join(os.path.dirname(os.path.abspath(__file__)), "log", "ros")
        if not self._can_write_dir(fallback):
            _runtime.push_log("warn", f"ROS 日志目录不可写：{current}，备选也失败：{fallback}")
            return
        os.environ["ROS_LOG_DIR"] = fallback
        _runtime.push_log("warn", f"ROS 日志目录 {current} 不可写，已改用 {fallback}")

    def _init_rclpy_idempotent(self) -> str | None:
        """Initialize or safely share the process default Context.

        A pre-initialized default context can be used by this worker's dedicated
        executor. The worker only shuts it down if this worker initialized it.
        """
        if rclpy.ok():
            self._owns_context = False
            _runtime.push_log("info", "检测到进程内已有有效 rclpy Context；使用专属 executor，不重复 init")
            return None
        try:
            rclpy.init(args=None)
            self._owns_context = True
            return None
        except Exception as exc:  # noqa: BLE001
            text = f"{type(exc).__name__}: {exc}"
            if "must only be called once" in text and rclpy.ok():
                self._owns_context = False
                _runtime.push_log("info", "rclpy Context 已初始化；使用专属 executor")
                return None
            return f"rclpy.init 失败：{text}"

    def _run_impl(self) -> None:
        state = _runtime.get_state()
        _runtime.push_log("info", f"ROS worker 启动 pid={os.getpid()} thread={threading.get_ident()}")
        if not _ENV_OK:
            msg = (f"lite 消息类型不可用（{_ENV_REASON}）。"
                   f"请先 source {ROSK}/setup_runtime.sh 再启动本应用")
            with state.lock:
                state.ros_error = msg
            _runtime.push_log("err", msg)
            return
        self._ensure_log_dir_writable()
        err = self._init_rclpy_idempotent()
        if err:
            with state.lock:
                state.ros_error = err
            _runtime.push_log("err", err)
            return
        with state.lock:
            state.ros_error = ""
        # 节点名带线程标识：同一进程若残留旧 worker，两者不会撞名（rosout 重复注册警告）
        node = Node(f"{_runtime.node_prefix}_{os.getpid() % 10000}_{threading.get_ident() % 1000}")
        self.node = node
        state.ros_ready = False
        q_cloud = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        q_small = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        q_static = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        q_status = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        q_path_global = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)

        for tool, name in (("loc", LOC_NODE), ("map", MAP_NODE)):
            for leaf in (LOC_SRV_DESC if tool == "loc" else MAP_SRV_DESC):
                self.srv_clients[leaf] = node.create_client(Trigger, f"{name}/{leaf}")
            self.param_clients[tool] = node.create_client(GetParameters, f"{name}/get_parameters")
            self.param_set_clients[tool] = node.create_client(SetParameters, f"{name}/set_parameters")

        self._sub(node, "/loc_status", _LOC_MSG, q_small, self._on_loc_status)
        self._sub(node, "/mapping_status", _MAP_MSG, q_small, self._on_mapping_status)
        self._sub(node, "/robot_pose", Odometry, q_small, self._on_pose)
        from tf2_msgs.msg import TFMessage
        q_model = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._sub(node, "/tf_static", TFMessage, q_model, self._on_model_tf)
        self._sub(node, '/robot_description', String, q_static, self._on_robot_description)
        self._sub(node, '/grid_map/environment_inflate', PointCloud2, q_cloud, self._on_nav_inflated)
        self._sub(node, "/body_pose", Odometry, q_small, self._on_body_pose)
        self._sub(node, "/n01/live_navigation/scan_body_pose", Odometry, q_cloud,
                  self._on_scan_body_pose)
        self._sub(node, "/n01/robot_footprint", PolygonStamped, q_static, self._on_robot_footprint)
        self._sub(node, "/localization_map", PointCloud2, q_cloud, self._on_loc_map)
        self._sub(node, "/n01/fast_lio/reference_map", PointCloud2, q_static,
                  self._on_loc_map)
        self._sub(node, "/cloud_map", PointCloud2, q_cloud, self._on_cloud)
        self._sub(node, "/n01/fast_lio/map", PointCloud2, q_cloud, self._on_cloud)
        self._sub(node, "/n01/fast_lio/relocalization_status", String, q_small,
                  self._on_fast_lio_relocalization_status)
        self._sub(node, "/livox/lidar/geo_filtered", PointCloud2, q_cloud, self._on_input_cloud)
        self._sub(node, "/n01/fast_lio/cloud_registered_body", PointCloud2, q_cloud,
                  self._on_fast_lio_body_cloud)
        # Data-chain liveness topics (read-only; no lifecycle side effects).
        self._sub(node, "/livox/lidar", PointCloud2, q_cloud,
                  self._chain_cb("livox_lidar"), raw=True)
        self._sub(node, "/livox/imu", Imu, q_small, self._chain_cb("livox_imu"), raw=True)
        self._sub(node, "/imu/data", Imu, q_small, self._chain_cb("imu_data"), raw=True)
        self._sub(node, "/imu/rpy/filtered", Vector3Stamped, q_small,
                  self._chain_cb("imu_rpy"), raw=True)
        self._sub(node, "/odom", Odometry, q_small, self._on_recording_odom)
        self._sub(node, "/joint_states", JointState, q_small, self._on_recording_joints)
        self._sub(node, "/n01/localization/pose", Odometry, q_small,
                  self._chain_cb("n01_pose"), raw=True)
        self._sub(node, "/n01/localization/status", DiagnosticArray, q_small,
                  self._chain_cb('n01_status'), raw=True)
        self._sub(node, "/cloud", PointCloud2, q_cloud,
                  self._on_live_map_cloud)
        self._sub(node, "/n01/live_navigation/readiness", String, q_small,
                  self._on_readiness)
        self._sub(node, "/n01/navigation/execution_status", String, q_small,
                  self._on_slow_status)
        self._sub(node, "/grid_map/reference_grid", OccupancyGrid, q_static, self._on_reference_grid)
        self._sub(node, "/grid_map/live_grid", OccupancyGrid, q_static, self._on_live_grid)
        self._sub(node, "/grid_map/planning_grid", OccupancyGrid, q_static, self._on_planning_grid)
        self._sub(node, "/grid_map/global_grid", OccupancyGrid, q_static, self._on_global_grid)
        self._sub(node, "/planning/search_grid", OccupancyGrid, q_static, self._on_search_grid)
        self._sub(node, "/grid_map/static_occupancy", PointCloud2, q_static, self._on_nav_static)
        self._sub(node, '/grid_map/fused_reference', PointCloud2, q_static,self._on_nav_fused)
        self._sub(node, '/grid_map/unconfirmed_risk', PointCloud2, q_cloud,self._on_nav_risk)
        self._sub(node, "/grid_map/occupancy", PointCloud2, q_cloud, self._on_nav_dynamic)
        self._sub(node, "/n01/live_navigation/navigation_ready", Bool, q_status, self._on_nav_ready)
        self._sub(node, "/n01/live_navigation/goal_gate_status", String, q_status, self._on_goal_status)
        self._sub(node, "/n01/live_navigation/system_health", String, q_status, self._on_nav_health)
        self._sub(node, '/grid_map/static_overlay_status', String, q_path_global,self._on_scene_status)
        self._sub(node, '/planning/status', String, q_path_global,self._on_planning_status)
        self._sub(node, GLOBAL_PATH_TOPIC, RosPath, q_path_global,
                  self._on_global_path)
        self._sub(node, LOCAL_PATH_TOPIC, RosPath,
                  q_path_global, self._on_plan_path)
        self._sub(node, "/n01/live_navigation/hive2_feasibility", String,
                  q_status, self._on_feasibility)
        self.pose_pub = node.create_publisher(PoseWithCovarianceStamped, INITIAL_POSE_TOPIC, 3)
        self.goal_pub = node.create_publisher(PoseStamped, GOAL_TOPIC, 3)
        self._sub(node, "/n01/live_navigation/goal_gated", PoseStamped, q_status, self._on_accepted_goal)
        self.route_enable_pub = node.create_publisher(Bool, '/n01/navigation/enable', 10)
        self.speed_limit_pub = node.create_publisher(Float64, '/n01/navigation/speed_limit', 10)
        self.pause_pub = node.create_publisher(Bool, '/n01/navigation/pause', 10)

        _runtime.push_log("info", f"ROS 节点 {node.get_name()} 已启动，开始订阅")

        # 用本线程专属 executor：rclpy.spin_once() 的默认全局 executor 是进程级单例，
        # 两个 worker 线程同时 spin 会报 "generator already executing"。
        executor = SingleThreadedExecutor()
        self.executor = executor
        executor.add_node(node)
        # Successful add_node is the application's ROS connection criterion.  It does
        # not depend on SLAM nodes/topics/services being present.
        self.connected.set()
        with state.lock:
            state.ros_ready = True
            state.ros_error = ""
        _runtime.push_log("info", "ROS Worker 已连接：executor 已接管应用节点")

        last_housekeeping = 0.0
        while not self.stop_flag.is_set() and rclpy.ok():
            callbacks_before = self._callback_seq
            try:
                executor.spin_once(timeout_sec=0.01)
                if self._callback_seq != callbacks_before:
                    batch_deadline = time.monotonic() + 0.012
                    for _ in range(24):
                        if time.monotonic() >= batch_deadline:
                            break
                        previous = self._callback_seq
                        executor.spin_once(timeout_sec=0.0)
                        if self._callback_seq == previous:
                            break
            except asyncio.CancelledError:
                _runtime.push_log("warn", "忽略一次回调取消；ROS 继续运行")
                time.sleep(0.05)
            except Exception as exc:  # noqa: BLE001
                _runtime.push_log("err", f"spin 异常: {exc}")
                time.sleep(0.2)
            # Latency-critical command and pose/goal publication stay on every cycle.
            self._drain_cmds()
            self._publish_initialpose()
            self._publish_goal()
            now = time.monotonic()
            if now - last_housekeeping >= 0.05:
                last_housekeeping = now
                self._flush_state_callbacks()
                self._service_waiting()
                self._service_pending()
                self._poll_params()
                self._check_nodes()
                self._census()
            if self._callback_seq != callbacks_before:
                # Explicitly release the GIL to other threads.
                time.sleep(0.01)
        try:
            executor.remove_node(node)
            executor.shutdown()
        except Exception:  # noqa: BLE001
            pass
        self.executor = None
        self.connected.clear()

        try:
            node.destroy_node()
        finally:
            if self._owns_context and rclpy.ok():
                rclpy.shutdown()
            self._owns_context = False
            state.ros_ready = False
            _runtime.push_log("info", "ROS 工作线程退出")

    def _sub(self, node, topic, msg_type, qos, cb, raw=False) -> None:
        if msg_type is None:
            return

        def tracked_cb(msg):
            self._callback_seq += 1
            cb(msg)

        try:
            if raw:
                try:
                    node.create_subscription(msg_type, topic, tracked_cb, qos, raw=True)
                except TypeError:
                    # Compatibility with older rclpy and lightweight test mocks.
                    node.create_subscription(msg_type, topic, tracked_cb, qos)
            else:
                node.create_subscription(msg_type, topic, tracked_cb, qos)
        except Exception as exc:  # noqa: BLE001
            _runtime.push_log("warn", f"订阅 {topic} 失败: {exc}")

    def _chain_cb(self, key):
        state = _runtime.get_state()
        def _cb(_msg):
            state.recv(key)
        return _cb

    def _coalesce_state_callback(self, key: str, msg, handler,
                                 min_period_s: float = 0.05) -> None:
        """Process state at <=20 Hz while retaining the newest skipped message."""
        if not hasattr(self, "_state_callback_last"):
            self._state_callback_last = {}
            self._state_callback_pending = {}
        now = time.monotonic()
        if now - self._state_callback_last.get(key, -math.inf) >= min_period_s:
            self._state_callback_last[key] = now
            self._state_callback_pending.pop(key, None)
            handler(msg)
        else:
            self._state_callback_pending[key] = (msg, handler, min_period_s)

    def _flush_state_callbacks(self) -> None:
        if not hasattr(self, "_state_callback_pending"):
            self._state_callback_last = {}
            self._state_callback_pending = {}
        now = time.monotonic()
        for key, (msg, handler, min_period_s) in list(self._state_callback_pending.items()):
            if now - self._state_callback_last.get(key, -math.inf) < min_period_s:
                continue
            self._state_callback_pending.pop(key, None)
            self._state_callback_last[key] = now
            handler(msg)

    # ---- 回调 ----
    def _on_loc_status(self, msg) -> None:
        state = _runtime.get_state()
        procs = _runtime.get_procs()
        with state.lock:
            native = state.fast_lio_relocalization
            stamp = state.recv_t.get("fast_lio_relocalization") or native.get("received_at")
            fresh = stamp is not None and time.monotonic() - stamp <= 4.0
            if not (fresh or (procs.desk_mode == "fast_lio_loc" and native)):
                state.loc.update(session=msg.session, map_loaded=bool(msg.map_loaded),
                                 reloc_ok=bool(msg.reloc_ok), reloc_fitness=float(msg.reloc_fitness))
        state.recv("loc_status")

    def _on_mapping_status(self, msg) -> None:
        state = _runtime.get_state()
        with state.lock:
            state.mapping["session"] = msg.session
        state.recv("mapping_status")

    def _on_robot_footprint(self, msg: PolygonStamped) -> None:
        state = _runtime.get_state()
        try:
            pts=[(float(p.x),float(p.y)) for p in msg.polygon.points]
        except Exception:  # noqa: BLE001
            return
        if len(pts)<3:return
        with state.lock:
            state.footprint_polygon=pts
            state.footprint_stamp=time.monotonic()

    def _on_body_pose(self, msg: Odometry) -> None:
        self._coalesce_state_callback("body_pose", msg, self._process_body_pose)

    def _process_body_pose(self, msg: Odometry) -> None:
        state = _runtime.get_state()
        q=msg.pose.pose.orientation
        new_control_pose=(float(msg.pose.pose.position.x),float(msg.pose.pose.position.y),
                          walk(q.x,q.y,q.z,q.w))
        new_tilt=(math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y)),
                  math.asin(max(-1.,min(1.,2*(q.w*q.y-q.z*q.x)))))
        with state.lock:
            state.body_pose_xyz = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                float(msg.pose.pose.position.z))
            visual_changed = (getattr(state, 'control_pose', None) != new_control_pose
                              or tuple(getattr(state, 'body_tilt', ())) != new_tilt)
            state.body_tilt=new_tilt
            state.control_pose=new_control_pose
            state.control_pose_stamp_age=(self.node.get_clock().now().nanoseconds-
                (msg.header.stamp.sec*10**9+msg.header.stamp.nanosec))/1e9
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp>getattr(state,'control_pose_stamp_ns',0):
                state.control_pose_revision=getattr(state,'control_pose_revision',0)+1
                if visual_changed:
                    state.render_rev = getattr(state, "render_rev", 0) + 1
            state.control_pose_stamp_ns=stamp
        state.recv("body_pose")

    def _on_scan_body_pose(self, msg: Odometry) -> None:
        state = _runtime.get_state()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        frame = str(msg.header.frame_id or "").lstrip("/")
        if frame != "map":
            return
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp_ns <= 0:
            return
        pose = (float(p.x), float(p.y), walk(q.x, q.y, q.z, q.w))
        if not all(math.isfinite(value) for value in pose):
            return
        with state.lock:
            changed = stamp_ns > state.scan_body_stamp_ns
            state.scan_body_pose = pose
            state.scan_body_stamp_ns = stamp_ns
            if state.scan_stamp_ns > 0:
                state.scan_pose_skew_ms = abs(stamp_ns - state.scan_stamp_ns) / 1_000_000.0
            if changed:
                state.render_rev = getattr(state, "render_rev", 0) + 1
        state.recv("scan_body_pose")

    def _on_slow_status(self, msg: String) -> None:
        state = _runtime.get_state()
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
        except (ValueError, TypeError):
            return
        with state.lock:
            if data.get('goal_id')!=state.plan_goal_ns and not (data.get('goal_id')==0 and data.get('state')=='DISABLED'):
                return
            if not state.navigation_task.observe_execution(data,time.monotonic()):return
        with state.lock:state.slow_feedback=dict(data)
        _runtime.get_task_state().feedback={**data,'received_at':time.monotonic()}
        with state.lock:
            events = state.motion_feedback.feed(data, time.monotonic())
            if _runtime.get_task_state().active:
                for event in events:event['notify']=False
            if events:
                state.slow_status = events[-1]['text']
            if events and events[-1]['notify']:
                state.motion_result = events[-1]['text']
        state.recv("slow_status")
        _runtime.publish_motion_events(events)

    def _on_model_tf(self, msg) -> None:
        state = _runtime.get_state()
        if not any(t.header.frame_id == 'base_link' and t.child_frame_id == 'lidar_link'
                   for t in msg.transforms):
            return
        conflict = any(t.child_frame_id in ('base_link','base_footprint') for t in msg.transforms)
        with state.lock:
            state.body_root_model_ready = not conflict

    def _on_pose(self, msg: Odometry) -> None:
        self._coalesce_state_callback("pose", msg, self._process_pose)

    def _on_fast_lio_relocalization_status(self, msg: String) -> None:
        state = _runtime.get_state()
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
        except (TypeError, ValueError):
            return
        valid = bool(payload.get("valid", False))
        payload["received_at"] = time.monotonic()
        with state.lock:
            state.fast_lio_relocalization = dict(payload)
            state.loc.update({
                "session": "tracking" if valid else "relocalization",
                "map_loaded": bool(payload.get("map_loaded", False)),
                "reloc_ok": valid,
                # The score contract is lower-is-better, so expose ICP RMSE,
                # not Open3D's higher-is-better overlap fitness.
                "reloc_fitness": payload.get("inlier_rmse"),
                "map_path": str(payload.get("map_file_path") or "—"),
            })
        state.recv("fast_lio_relocalization")

    def _process_pose(self, msg: Odometry) -> None:
        state = _runtime.get_state()
        p = msg.pose.pose
        yaw = walk(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        new_pose = (float(p.position.x), float(p.position.y), yaw)
        stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        stamp_age=(self.node.get_clock().now().nanoseconds-stamp_ns)/1e9
        with state.lock:
            changed = stamp_ns > state.pose_stamp_ns
            if changed:
                state.pose_revision += 1
                if state.pose != new_pose:
                    state.render_rev = getattr(state, "render_rev", 0) + 1
            state.pose_stamp_ns=stamp_ns
            state.pose_stamp_age_at_rx=stamp_age
            state.pose = new_pose
            state.pose_z = float(p.position.z)
            state.pose_frame = msg.header.frame_id or ""
            state.pose_child_frame = msg.child_frame_id or ""
            state.pose_snapshot = dict(stamp_ns=stamp_ns, frame=msg.header.frame_id,
                child_frame=msg.child_frame_id, position=[p.position.x,p.position.y,p.position.z],
                quaternion=[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w],
                covariance=list(msg.pose.covariance))
            state.trail.append((float(p.position.x), float(p.position.y), yaw))
        state.recv("pose")

    def _on_recording_odom(self, msg: Odometry) -> None:
        self._coalesce_state_callback("odom", msg, self._process_recording_odom, 0.066)

    def _process_recording_odom(self, msg: Odometry) -> None:
        state = _runtime.get_state()
        v=msg.twist.twist
        with state.lock:
            state.odom_snapshot=dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                frame=msg.header.frame_id,child_frame=msg.child_frame_id,
                linear=[v.linear.x,v.linear.y,v.linear.z],angular=[v.angular.x,v.angular.y,v.angular.z])
        state.recv('odom')

    def _on_recording_joints(self, msg: JointState) -> None:
        self._coalesce_state_callback("joint_states", msg, self._process_recording_joints, 0.10)

    def _process_recording_joints(self, msg: JointState) -> None:
        state = _runtime.get_state()
        now=time.monotonic()
        age=(self.node.get_clock().now().nanoseconds-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)/1e9
        if -.2<=age<=.5:
            with state.lock:
                for name,position in zip(msg.name,msg.position):
                    if math.isfinite(position):
                        state.projection_joints[name]=float(position)
                        state.projection_joint_times[name]=now
                state.projection_seq+=1
        with state.lock:
            state.joint_snapshot=dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                names=list(msg.name),position=list(msg.position),velocity=list(msg.velocity))
        state.recv('joint_states')

    def _on_loc_map(self, msg: PointCloud2) -> None:
        state = _runtime.get_state()
        frame = str(msg.header.frame_id or "").lstrip("/")
        if frame != "map":
            with state.lock:
                state.loc_map_rejected_count += 1
                rejected_count = state.loc_map_rejected_count
                state.loc_map_last_rejected_frame = frame or "<empty>"
            if rejected_count == 1 or rejected_count % 20 == 0:
                _runtime.push_log("warn", f"拒绝非 map 定位先验点云 frame={frame or '<empty>'} "
                         f"count={rejected_count}")
            return
        if not self._allow_cloud_decode("loc_map", 0.5):
            return
        xyz = _runtime.pc2_to_xyz(msg)
        with state.lock:
            state.loc_pts = xyz
            state.loc_seq += 1
            state.loc_map_frame = "map"
            state.loc_map_revision += 1
            state.render_rev = getattr(state, "render_rev", 0) + 1
        state.recv("loc_map")

    def _allow_cloud_decode(self, key: str, min_period_s: float) -> bool:
        ts = getattr(self, '_cloud_decode_ts', None)
        if ts is None:
            ts = {}
            self._cloud_decode_ts = ts
        now = time.monotonic()
        if now - ts.get(key, 0.0) < min_period_s:
            return False
        ts[key] = now
        return True

    def _on_cloud(self, msg: PointCloud2) -> None:
        # fastlio_mapping remains alive as the odometry engine of the saved-map
        # localization desk.  Its periodic map is an internal working cloud,
        # not a mapping-session result; decoding/marking it as cloud_map makes
        # the automatic presentation flip to mapping and wastes substantial CPU.
        state = _runtime.get_state()
        procs = _runtime.get_procs()
        if procs.desk_mode == "fast_lio_loc":
            return
        frame = str(msg.header.frame_id or "").lstrip("/")
        localization_mode = (_runtime.effective_session_mode() == "localization")
        if localization_mode and frame != "map":
            with state.lock:
                state.cloud_map_rejected_count = getattr(
                    state, "cloud_map_rejected_count", 0) + 1
            return
        state.recv("cloud_map")
        if not self._allow_cloud_decode("cloud_map", 2.0):
            return
        xyz = _runtime.pc2_to_xyz(msg)
        with state.lock:
            state.cloud_pts = xyz
            state.cloud_frame = frame
            state.cloud_seq += 1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_input_cloud(self, msg: PointCloud2) -> None:
        state = _runtime.get_state()
        state.recv("input_cloud_vendor")
        state.recv("input_cloud")
        with state.lock:
            state.input_cloud = msg
            state.input_cloud_source = "/livox/lidar/geo_filtered"
        self._capture_auto_reloc_scan(msg)

    def _on_fast_lio_body_cloud(self, msg: PointCloud2) -> None:
        """Use FAST-LIO's body cloud only while the vendor input is absent/stale."""
        state = _runtime.get_state()
        if not self._allow_cloud_decode("fast_lio_body_input", 0.5):
            return
        vendor_age = state.age_of("input_cloud_vendor")
        if vendor_age is not None and vendor_age <= 1.0:
            return
        state.recv("input_cloud")
        with state.lock:
            state.input_cloud = msg
            state.input_cloud_source = "/n01/fast_lio/cloud_registered_body"
        self._capture_auto_reloc_scan(msg)

    def _capture_auto_reloc_scan(self, msg: PointCloud2) -> None:
        state = _runtime.get_state()
        if getattr(state, "auto_reloc_capture_scan", False):
            xyz = _runtime.pc2_to_xyz(msg)
            if xyz is not None and len(xyz) > 0:
                with state.lock:
                    state.auto_reloc_scan_xyz = xyz
                    state.auto_reloc_scan_frame = str(msg.header.frame_id or "")
                    state.auto_reloc_capture_scan = False

    def _on_live_map_cloud(self, msg: PointCloud2) -> None:
        state = _runtime.get_state()
        if msg.header.frame_id.lstrip('/')!='map':return
        state.recv('bridge_cloud')
        with state.lock:
            in_mapping = (state.mapping.get('session') == 'mapping')
            collect_floor = in_mapping and len(state.mapping_floor_cells) < 200_000
        if not self._allow_cloud_decode("bridge_cloud", 0.50 if in_mapping else 0.45):
            return
        xyz=_runtime.pc2_to_xyz(msg)
        scan_stamp_ns = (int(msg.header.stamp.sec) * 1_000_000_000
                         + int(msg.header.stamp.nanosec))
        cells = set()
        # The bridge labels ground using the pose at scan acquisition.
        if (collect_floor and msg.height == 1
                and not msg.is_bigendian and msg.point_step == 16
                and [(f.name, f.offset, f.datatype, f.count) for f in msg.fields]
                == [('x', 0, 7, 1), ('y', 4, 7, 1), ('z', 8, 7, 1), ('ground', 12, 7, 1)]
                and len(msg.data) == msg.width * 16):
            samples = np.frombuffer(msg.data, dtype='<f4').reshape(-1, 4)
            floor = samples[(samples[:, 3] > .5) & np.isfinite(samples).all(axis=1), :2]
            cells = set(map(tuple, np.floor(floor / .1).astype(np.int64)))
        with state.lock:
            state.live_pts=xyz
            state.scan_stamp_ns = scan_stamp_ns
            if state.scan_body_stamp_ns > 0 and scan_stamp_ns > 0:
                state.scan_pose_skew_ms = abs(
                    state.scan_body_stamp_ns - scan_stamp_ns) / 1_000_000.0
            if cells and state.mapping.get('session') == 'mapping':
                before = len(state.mapping_floor_cells)
                state.mapping_floor_cells.update(cells)
                if len(state.mapping_floor_cells) > before:
                    state.mapping_floor_seq = getattr(state, 'mapping_floor_seq', 0) + 1
            state.live_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_robot_description(self,msg):
        state = _runtime.get_state()
        try:
            model=RobotProjection(msg.data);error=''
        except Exception as exc:
            model=None;error=str(exc)
        if model is not None and isinstance(msg.data, str) and msg.data.strip():
            cache_path = _runtime.description_cache()
            tmp_path = cache_path.with_name(
                f".{cache_path.name}.{os.getpid()}.{uuid.uuid4().hex}.tmp")
            try:
                cache_path.parent.mkdir(parents=True, exist_ok=True)
                tmp_path.write_text(msg.data, encoding="utf-8")
                os.replace(tmp_path, cache_path)
            except OSError as exc:
                _runtime.push_log("warn", f"URDF 本地缓存写入失败：{exc}")
            finally:
                try:
                    tmp_path.unlink(missing_ok=True)
                except OSError:
                    pass
        with state.lock:
            state.robot_projection=model;state.robot_projection_error=error
            state.robot_description_xml=msg.data
            state.projection_seq+=1
        state.recv('robot_model')

    def _on_nav_inflated(self,msg):
        state = _runtime.get_state()
        if msg.header.frame_id.lstrip('/')!='map':return
        state.recv('nav_inflated')
        if not self._allow_cloud_decode("nav_inflated", 0.45):
            return
        xyz=_runtime.pc2_to_xyz(msg)
        with state.lock:
            body=getattr(state,'body_pose_xyz',None)
        if xyz is not None and body is not None:
            xyz=xyz[np.abs(xyz[:,2]-body[2])<=.05]
            if len(xyz):
                q=np.floor(xyz[:,:2]/.05).astype(np.int64)
                keys=(q[:,0]<<32)^(q[:,1]&0xFFFFFFFF)
                _,ids=np.unique(keys,return_index=True)
                xyz=xyz[ids]
        with state.lock:
            state.nav_inflated_pts=xyz;state.nav_inflated_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_nav_static(self, msg: PointCloud2) -> None:
        state = _runtime.get_state()
        state.recv("nav_static")
        if not self._allow_cloud_decode("nav_static", 0.45):
            return
        xyz = _runtime.pc2_to_xyz(msg)
        with state.lock:
            state.nav_static_pts = xyz
            state.nav_map_seq += 1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_nav_dynamic(self, msg: PointCloud2) -> None:
        state = _runtime.get_state()
        state.recv("nav_dynamic")
        if not self._allow_cloud_decode("nav_dynamic", 0.45):
            return
        xyz = _runtime.pc2_to_xyz(msg)
        with state.lock:
            state.nav_dyn_pts = xyz
            state.nav_scan_stamp_ns = int(msg.header.stamp.sec)*1_000_000_000+int(msg.header.stamp.nanosec)
            state.nav_map_seq += 1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_nav_ready(self, msg) -> None:
        state = _runtime.get_state()
        with state.lock:
            state.nav_ready = bool(msg.data)
        state.recv("nav_ready")

    @staticmethod
    def _json_or_empty(text: str) -> dict:
        try:
            value = json.loads(text)
            return value if isinstance(value, dict) else {}
        except (ValueError, TypeError):
            return {}

    def _on_goal_status(self, msg: String) -> None:
        state = _runtime.get_state()
        with state.lock:
            state.goal_status = self._json_or_empty(msg.data)
        state.recv("goal_status")

    def _on_nav_health(self, msg: String) -> None:
        state = _runtime.get_state()
        with state.lock:
            state.nav_health = self._json_or_empty(msg.data)
        state.recv("nav_health")

    def _on_readiness(self, msg: String) -> None:
        # 桥接的 0.5 s 诊断：保存下来，供数据链说明 /cloud、/body_pose 红色根因。
        state = _runtime.get_state()
        with state.lock:
            state.readiness = self._json_or_empty(msg.data)
        state.recv("readiness")

    def _on_feasibility(self, msg: String) -> None:
        state = _runtime.get_state()
        with state.lock:
            state.feasibility = self._json_or_empty(msg.data)
        state.recv("feasibility")

    def _on_nav_fused(self,msg):
        state = _runtime.get_state()
        state.recv('nav_fused')
        if not self._allow_cloud_decode('nav_fused', 0.50):
            return
        xyz=_runtime.pc2_to_xyz(msg)
        with state.lock:
            state.nav_fused_pts=xyz;state.nav_map_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_reference_grid(self,msg):
        state = _runtime.get_state()
        try:
            data=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width)
        except Exception:  # noqa: BLE001
            return
        with state.lock:
            first=getattr(state,'ref_grid',None) is None
            state.ref_grid=(data,msg.info.origin.position.x,msg.info.origin.position.y,
                            msg.info.resolution,time.monotonic())
            state.grid_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1
        if first:
            _runtime.push_log('info', f"参考栅格已收到：{data.shape[1]}×{data.shape[0]}，占用 {int((data==100).sum())}")
        state.recv('grid_map')

    def _on_live_grid(self,msg):
        state = _runtime.get_state()
        state.recv('grid_map')
        if getattr(state,'live_grid',None) is not None and not self._allow_cloud_decode('live_grid', 0.45):
            return
        try:
            data=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width)
        except Exception:  # noqa: BLE001
            return
        with state.lock:
            first=getattr(state,'live_grid',None) is None
            state.live_grid=(data,msg.info.origin.position.x,msg.info.origin.position.y,
                             msg.info.resolution,time.monotonic())
            state.grid_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1
        if first:
            _runtime.push_log('info', f"实时栅格已收到：{data.shape[1]}×{data.shape[0]}，占用 {int((data==100).sum())}")

    def _on_search_grid(self, msg):
        state = _runtime.get_state()
        if (msg.header.frame_id != 'map' or msg.info.resolution <= 0
                or msg.info.width * msg.info.height != len(msg.data)):
            return
        if getattr(state, 'search_grid', None) is not None and not self._allow_cloud_decode('search_grid', 0.45):
            return
        data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        with state.lock:
            state.search_grid = (data, msg.info.origin.position.x, msg.info.origin.position.y,
                                 msg.info.resolution, time.monotonic())
            state.grid_seq += 1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_planning_grid(self, msg):
        state = _runtime.get_state()
        data = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        with state.lock:
            state.planning_grid = (data, msg.info.origin.position.x, msg.info.origin.position.y,
                                   msg.info.resolution, time.monotonic())
            state.grid_seq += 1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_global_grid(self,msg):
        state = _runtime.get_state()
        if getattr(state,'global_grid',None) is not None and not self._allow_cloud_decode('global_grid', 0.45):
            return
        try:
            data=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width)
        except Exception:  # noqa: BLE001
            return
        with state.lock:
            state.global_grid=(data,msg.info.origin.position.x,msg.info.origin.position.y,
                               msg.info.resolution,time.monotonic())
            state.grid_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_nav_risk(self,msg):
        state = _runtime.get_state()
        state.recv('nav_risk')
        if not self._allow_cloud_decode('nav_risk', 0.45):
            return
        xyz=_runtime.pc2_to_xyz(msg)
        with state.lock:
            state.nav_risk_pts=xyz;state.nav_risk_seq+=1
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_scene_status(self,msg):
        state = _runtime.get_state()
        now = time.monotonic()
        data = self._json_or_empty(msg.data)
        with state.lock:
            inlier = data.get("prior_inlier_ratio")
            try:
                low_inlier = float(inlier) < 0.5
            except (TypeError, ValueError):
                low_inlier = False
            if low_inlier:
                if getattr(state, "scene_low_inlier_since", None) is None:
                    state.scene_low_inlier_since = now
            else:
                state.scene_low_inlier_since = None
            try:
                drift_events = int(data.get("posterior_drift_events", 0) or 0)
            except (TypeError, ValueError):
                drift_events = 0
            last_drift_events = getattr(state, "scene_last_drift_events", 0)
            if drift_events > last_drift_events:
                state.scene_drift_event_monotonic = now
            state.scene_last_drift_events = max(last_drift_events, drift_events)
            data["_received_monotonic"] = now
            data["_low_inlier_since_monotonic"] = state.scene_low_inlier_since
            data["_drift_event_monotonic"] = getattr(
                state, "scene_drift_event_monotonic", None)
            state.scene_status=data
        state.recv('scene_status')

    def _on_planning_status(self,msg):
        state = _runtime.get_state()
        data=self._json_or_empty(msg.data)
        with state.lock:state.planning_status=data
        state.recv('planning_status')

    def _on_accepted_goal(self, msg):
        state = _runtime.get_state()
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        p, q = msg.pose.position, msg.pose.orientation
        if msg.header.frame_id != 'map' or stamp <= 0 or not all(
                math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)):
            return
        with state.lock:
            if stamp <= state.plan_goal_ns:
                return
            state.clear_task_display()
            state.goal_seq += 1
            state.plan_goal_ns = stamp
            state.goal_target = (float(p.x), float(p.y))
            state.external_goal_yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            state.plan_pending = state.global_pending = True
            state.navigation_task.begin_goal(state.goal_seq)
            state.render_rev = getattr(state, "render_rev", 0) + 1

    def _on_global_path(self, msg: RosPath) -> None:
        state = _runtime.get_state()
        points = [(float(p.pose.position.x), float(p.pose.position.y))
                  for p in msg.poses]
        stamp_ns = (int(msg.header.stamp.sec) * 1000000000
                    + int(msg.header.stamp.nanosec))
        with state.lock:
            render_before = (state.global_seq, getattr(state, "global_active", False),
                             getattr(state, "global_stale", False))
            if not points:
                # 空 Path 是“清空”信号（当前 scan_planner 实际不会发，属防御）：
                # 只清活动态，不再提前 return，保证 recv 与状态一致。
                if state.global_pts:
                    state.global_active = False
                    state.global_stale = True
                    state.global_seq += 1
            else:
                pending = state.global_pending
                goal_ns = state.plan_goal_ns
                old_replay = bool(
                    pending and goal_ns and stamp_ns
                    and stamp_ns + 1_000_000_000 < goal_ns)
                if old_replay:
                    state.global_stale = bool(state.global_pts)
                    state.global_seq += 1
                else:
                    state.global_xy = points
                    state.global_pts = len(points)
                    state.global_frame = msg.header.frame_id or ""
                    state.global_active = True
                    state.global_stale = False
                    state.global_pending = False
                    state.global_success_ns = time.time_ns()
                    target = state.goal_target
                    state.global_goal_distance = (
                        math.hypot(points[-1][0] - target[0],
                                   points[-1][1] - target[1])
                        if target is not None else None)
                    visual=path_visual_key(points)
                    if visual!=getattr(state,'global_visual_key',None):
                        state.global_visual_key=visual;state.global_seq+=1
            if render_before != (state.global_seq, state.global_active, state.global_stale):
                state.render_rev = getattr(state, "render_rev", 0) + 1
        state.recv("global_path")

    def _on_plan_path(self, msg: RosPath) -> None:
        state = _runtime.get_state()
        points = [(float(p.pose.position.x), float(p.pose.position.y))
                  for p in msg.poses]
        path_stamp_ns = (int(msg.header.stamp.sec) * 1000000000
                         + int(msg.header.stamp.nanosec))
        with state.lock:
            render_before = (state.plan_seq, getattr(state, "plan_active", False),
                             getattr(state, "plan_stale", False))
            if points:
                pending = state.plan_pending
                goal_ns = state.plan_goal_ns
                # The trajectory monitor replays the last active path. A replay
                # of the previous goal must not satisfy the new goal. Compare
                # the Path header stamp with the goal send time (1 s clock
                # tolerance for DDS/clock granularity).
                old_replay = bool(
                    pending and goal_ns and path_stamp_ns
                    and path_stamp_ns + 1_000_000_000 < goal_ns)
                if old_replay:
                    state.plan_pending = True
                    state.plan_active = False
                    state.plan_stale = bool(state.plan_pts)
                    state.plan_seq += 1
                else:
                    state.plan_xy = points
                    state.plan_pts = len(points)
                    state.plan_frame = msg.header.frame_id or ""
                    state.plan_active = True
                    state.plan_stale = False
                    state.plan_pending = False
                    state.plan_success_ns = time.time_ns()
                    state.plan_success_stamp_ns = path_stamp_ns
                    target = state.goal_target
                    if target is not None:
                        state.plan_goal_distance = math.hypot(
                            points[-1][0] - target[0], points[-1][1] - target[1])
                    else:
                        state.plan_goal_distance = None
                    visual=path_visual_key(points)
                    if visual!=getattr(state,'plan_visual_key',None):
                        state.plan_visual_key=visual;state.plan_seq+=1
            elif state.plan_pts:
                # An empty Path clears the active window. Keep the last
                # non-empty path for display until the next point/plan.
                state.plan_active = False
                state.plan_stale = True
                state.plan_seq += 1
            if render_before != (state.plan_seq, state.plan_active, state.plan_stale):
                state.render_rev = getattr(state, "render_rev", 0) + 1
        state.recv("plan_path")

    # ---- 服务调用 ----
    def _drain_cmds(self) -> None:
        state = _runtime.get_state()
        while True:
            try:
                kind, name, desc, cb = state.cmdq.get_nowait()
            except queue.Empty:
                return
            client = self.srv_clients.get(name)
            if client is None:
                _runtime.push_log("err", f"{desc}: 未知服务 {name}")
                cb(False, "未知服务")
                continue
            self.svc_wait.append((name, client, desc, cb, time.monotonic()))

    def _service_waiting(self) -> None:
        keep = deque()
        for name, client, desc, cb, t0 in self.svc_wait:
            if time.monotonic() - t0 > 5.0:
                _runtime.push_log("err", f"{desc}: 服务 /{name} 5s 内不可用（节点未启动？）")
                cb(False, "服务不可用")
                continue
            if not client.service_is_ready():
                keep.append((name, client, desc, cb, t0))
                continue
            try:
                fut = client.call_async(Trigger.Request())
            except Exception as exc:  # noqa: BLE001
                _runtime.push_log("err", f"{desc}: 调用异常 {exc}")
                cb(False, str(exc))
                continue
            self.pending_calls.append((name, fut, cb, desc, time.monotonic()))
            _runtime.push_log("info", f"已发送服务请求 {name}")
            cb(None, "已发送")   # 立即反馈“已发送”，结果稍后到
        self.svc_wait = keep

    def _service_pending(self) -> None:
        keep = []
        for name, fut, cb, desc, t0 in self.pending_calls:
            if not fut.done():
                if time.monotonic() - t0 > 10.0:
                    _runtime.push_log("err", f"{desc}: 10s 无响应，放弃等待")
                    cb(False, "超时")
                    continue
                keep.append((name, fut, cb, desc, t0))
                continue
            try:
                resp = fut.result()
                ok = bool(resp.success)
                text = str(resp.message or "")
                _runtime.push_log("ok" if ok else "err", f"{desc}: {'成功' if ok else '失败'} {text}")
                cb(ok, text)
            except Exception as exc:  # noqa: BLE001
                _runtime.push_log("err", f"{desc}: 结果异常 {exc}")
                cb(False, str(exc))
        self.pending_calls = keep

    def _publish_initialpose(self) -> None:
        state = _runtime.get_state()
        payload = None
        with state.lock:
            if state.pending_initialpose is not None:
                payload = state.pending_initialpose
                state.pending_initialpose = None
        if payload is None or self.pose_pub is None:
            return
        yaw = payload["yaw"]
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = payload["frame"]
        msg.pose.pose.position.x = payload["x"]
        msg.pose.pose.position.y = payload["y"]
        with state.lock:
            current_z = state.pose_z
        if current_z is not None:
            msg.pose.pose.position.z = float(current_z)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = cov[35] = 0.01
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)
        _runtime.push_log("info", f"/initialpose 已发布（{payload['frame']}，仅重定位会话接受）")

    def _publish_goal(self) -> None:
        state = _runtime.get_state()
        payload = None
        with state.lock:
            if state.pending_goal is not None:
                payload = state.pending_goal
                state.pending_goal = None
        if payload is None or self.goal_pub is None:
            return
        yaw = float(payload["yaw"])
        msg = PoseStamped()
        msg.header.stamp.sec=payload["goal_id"]//10**9
        msg.header.stamp.nanosec=payload["goal_id"]%10**9
        msg.header.frame_id = str(payload["frame"])
        msg.pose.position.x = float(payload["x"])
        msg.pose.position.y = float(payload["y"])
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_pub.publish(msg)
        _runtime.push_log("info", f"已发布导航目标 map ({msg.pose.position.x:.2f}, "
                         f"{msg.pose.position.y:.2f}) yaw={math.degrees(yaw):.1f}°")

    def _poll_params(self) -> None:
        now = time.monotonic()
        if now < self.param_next:
            return
        self.param_next = now + 10.0
        jobs = (("loc", ["map_path"]), ("map", ["save_dir"]))
        for tool, names in jobs:
            client = self.param_clients.get(tool)
            if client is None or not client.service_is_ready():
                continue
            try:
                req = GetParameters.Request()
                req.names = names
                fut = client.call_async(req)
                fut.add_done_callback(lambda f, t=tool: self._on_param_result(t, f))
            except Exception:  # noqa: BLE001
                pass

    def _check_nodes(self) -> None:
        """用节点参数服务是否就绪推断 loc/map 节点在位。1 Hz。"""
        state = _runtime.get_state()
        now = time.monotonic()
        if now - self.last_node_check < 1.0:
            return
        self.last_node_check = now
        with state.lock:
            state.loc_node_up = bool(
                self.param_clients.get("loc") and self.param_clients["loc"].service_is_ready())
            state.map_node_up = bool(
                self.param_clients.get("map") and self.param_clients["map"].service_is_ready())

    def force_census(self) -> None:
        """让下一次 spin 循环立刻重做普查。"""
        self.last_census = 0.0

    def _census(self) -> None:
        """全图节点普查 + 关键话题发布者计数。0.2 Hz 上限，全部只读。

        数据源：rclpy 图 API（DDS 发现结果），不走 ros2 CLI，
        因此不需要 daemon、直接读取当前 ROS_DOMAIN_ID 的 DDS 发现结果。
        """
        state = _runtime.get_state()
        procs = _runtime.get_procs()
        now = time.monotonic()
        interval = 5.0 if _runtime.diagnostics_tab_active() else 20.0
        if self.node is None or (self.last_census and now - self.last_census < interval):
            return
        self.last_census = now
        try:
            pairs = self.node.get_node_names_and_namespaces()
        except Exception as exc:  # noqa: BLE001
            _runtime.push_log("warn", f"节点普查失败: {exc}")
            return

        counts: dict[str, int] = {}
        for name, ns in pairs:
            key = _abs_name(name, ns)
            counts[key] = counts.get(key, 0) + 1
        dups = sorted(n for n, c in counts.items() if c > 1)

        pubs: dict[str, list[str]] = {}
        for topic in CENSUS_TOPICS:
            try:
                infos = self.node.get_publishers_info_by_topic(topic)
            except Exception:  # noqa: BLE001
                infos = []
            pubs[topic] = sorted({_abs_name(i.node_name, i.node_namespace) for i in infos})

        snap = _ps_snapshot()          # 每次普查只取一次宿主进程/性能快照
        with procs.lock:
            desk_mode = procs.desk_mode
        nav_active = any(
            any(token in name for token in
                ("scan_planner", "navigation_controller", "static_map",
                 "dynamic_obstacle_tracker"))
            for name in counts
        )
        # 不持有 state.lock；复用本轮 census 的 ps，既不增加 timer 也不增加 ps。
        _runtime.perf_logger().sample(desk_mode=desk_mode, nav_active=nav_active,
                           snapshot=snap, now_mono=now)
        rows = []
        for name in sorted(counts):
            base = name.lstrip("/")
            supported = _node_hints(name)[1] is not None
            plan = _runtime.node_kill_plan(base, snap) if supported else None
            protected = bool(plan and plan["protected"] and not plan["killable"] and not plan.get("unmanaged"))
            killable = plan["killable"] if plan else []
            unmanaged = plan.get("unmanaged", []) if plan else []
            # PPID=1 仅作为“父进程已退出”的提示；不能据此判断归属或自动停止。
            orphan_pids = [p["pid"] for p in (killable + unmanaged)
                           if p.get("ppid") == 1]
            if name.startswith("/" + _runtime.node_prefix):
                owner = "本应用进程（线程）"
            elif plan and (plan["killable"] or unmanaged):
                visible = plan["killable"] + unmanaged
                owner = "、".join(_fmt_proc(p) for p in visible[:2])
                if len(visible) > 2:
                    owner += f" +{len(visible) - 2}"
                if plan["killable"]:
                    owner += "（本应用受管，可停止）"
                elif unmanaged:
                    owner += "（外部/未登记进程，只展示）"
                if orphan_pids:
                    owner += "（PPID=1，父进程已退出）"
                if plan["protected"]:
                    owner += "（另有受保护 " + "、".join(
                        f"pid {p['pid']}" for p in plan["protected"][:2]) + "）"
            elif plan and plan["protected"]:
                owner = "受保护 " + "、".join(f"pid {p['pid']}"
                                             for p in plan["protected"][:2])
            elif supported:
                owner = "未找到宿主进程"
            else:
                # 白名单外（例如 N01 导航栈）：宽松匹配只为定位“谁占了同名节点”，
                # 本应用不会停止这些进程。
                avail, _known = host_procs(base, snap)
                if avail:
                    owner = "、".join(_fmt_proc(p) for p in avail[:2])
                    if len(avail) > 2:
                        owner += f" +{len(avail) - 2}"
                    owner += "（仅展示，不在可停止白名单）"
                else:
                    owner = "—"
            if protected:
                status = "重复·受保护" if counts[name] > 1 else "受保护"
            elif counts[name] > 1:
                status = "重复·孤儿" if orphan_pids else "重复"
            elif orphan_pids:
                status = "孤儿（残留）"
            else:
                status = "正常"
            rows.append({
                "name": name,
                "count": counts[name],
                "owner": owner,
                "state": status,
                "killable": bool(plan and plan["killable"]),
            })

        with state.lock:
            state.node_rows = rows
            state.dup_groups = dups
            state.topic_pubs = pubs
            state.census_at = time.monotonic()
            detail_target = getattr(state, "node_detail_target", None)
        if detail_target:
            namespace, _, short_name = detail_target.rpartition("/")
            try:
                sections = []
                for title, getter in (
                        ("发布", self.node.get_publisher_names_and_types_by_node),
                        ("订阅", self.node.get_subscriber_names_and_types_by_node)):
                    entries = getter(short_name, namespace or "/")
                    sections.append(title + "：\n" + ("\n".join(
                        f"  {topic}  [{', '.join(types)}]" for topic, types in sorted(entries)) or "  —"))
                detail = detail_target + "\n" + "\n\n".join(sections)
            except Exception as exc:
                detail = f"{detail_target}：接口读取失败（节点可能已退出）：{exc}"
            with state.lock:
                if getattr(state, "node_detail_target", None) == detail_target:
                    state.node_detail = detail
        # 只在重名/孤儿集合变化时记日志：否则每 2 秒重复一条，把运行日志刷满
        sig = tuple(dups)
        if sig != self.last_dup_sig:
            if dups:
                _runtime.push_log("warn", f"节点普查：发现 {len(dups)} 组重名节点 {dups}")
            elif self.last_dup_sig:
                _runtime.push_log("ok", "节点普查：重名已消失")
            self.last_dup_sig = sig
        osig = tuple(r["name"] for r in rows if "孤儿" in r["state"])
        if osig != self.last_orphan_sig:
            if osig:
                _runtime.push_log("warn", f"节点普查：未托管残留 {list(osig)}（ppid=1，父 launch "
                                  f"已死；所有权未确认，仅展示不自动清理）")
            elif self.last_orphan_sig:
                _runtime.push_log("ok", "节点普查：未托管残留已清零")
            self.last_orphan_sig = osig

    def _on_param_result(self, tool: str, fut) -> None:
        state = _runtime.get_state()
        try:
            vals = fut.result().values
            text = vals[0].string_value if vals else ""
        except Exception:  # noqa: BLE001
            return
        with state.lock:
            if tool == "loc":
                state.loc["map_path"] = text or "(空)"
            else:
                state.mapping["save_dir"] = text or "(空)"
