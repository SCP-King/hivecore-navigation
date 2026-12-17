"""Owned process groups and navigation lifecycle management."""

import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from gui_config import (
    DEFAULT_FAST_LIO_MAP, DESK_CHAIN_NODES, FAST_LIO_NODES, GUARD_SCRIPT,
    LOCALIZATION_PARAMS, LOC_NODE, MAPPING_BAG_DIR, MAPPING_BAG_TOPICS,
    MAPPING_PARAMS, MAP_NODE, NAV_REPO, NAV_RVIZ_CONFIG, RUNTIME_DIR,
    STATIC_TF_PARAMS,
)


@dataclass(frozen=True)
class SupervisorRuntime:
    """Callbacks resolve mutable process-wide dependencies at call time."""

    get_state: Callable[[], Any]
    push_log: Callable[[str, str], None]
    start_ticks: Callable[[int], int | None]
    keep_line: Callable[[str], bool]
    publish_motion_events: Callable[[list], None]
    clear_fast_status_locked: Callable[[], None]
    run_navigation: Callable[..., tuple[bool, str]]


def configure_runtime(runtime: SupervisorRuntime) -> None:
    global _runtime
    _runtime = runtime


_runtime: SupervisorRuntime


class ProcManager:
    """管理 desk、RViz、Foxglove bridge；子进程继承已 source 的环境。"""

    def __init__(self, runtime_logs_dir: str | Path | None = None) -> None:
        self.lock = threading.Lock()
        self.procs: dict[str, dict] = {}
        self.desk_mode = ""
        self.slam_selection = {}
        self.bag_path = ""
        self.runtime_logs_dir = Path(runtime_logs_dir or (RUNTIME_DIR / "logs"))
        self.active_desk_log_path: str | None = None
        self.last_desk_log_path: str | None = None

    def _open_desk_log(self):
        mode = re.sub(r"[^a-zA-Z0-9_-]+", "_", self.desk_mode or "unknown")
        path = self.runtime_logs_dir / f"desk_{mode}_{time.strftime('%Y%m%d_%H%M%S')}.log"
        try:
            self.runtime_logs_dir.mkdir(parents=True, exist_ok=True)
            stream = path.open("a", encoding="utf-8", buffering=1)
        except OSError as exc:
            _runtime.push_log("warn", f"desk 完整日志无法落盘：{exc}")
            return None, None
        self.active_desk_log_path = self.last_desk_log_path = str(path)
        return stream, path

    def running(self, key: str) -> bool:
        with self.lock:
            item = self.procs.get(key)
            return bool(item and item["proc"].poll() is None)

    def status_text(self) -> str:
        with self.lock:
            items = []
            for key, item in self.procs.items():
                if item["proc"].poll() is None:
                    items.append(item["desc"])
        return "、".join(items) if items else "无"

    def _spawn(self, key: str, cmd: list[str], desc: str, env=None) -> bool:
        desk_log = desk_log_path = None
        with self.lock:
            old = self.procs.get(key)
            if old and old["proc"].poll() is None:
                _runtime.push_log("warn", f"{desc} 已在运行")
                return False
            if not os.path.isfile(GUARD_SCRIPT):
                _runtime.push_log("err", f"生命周期看门狗缺失：{GUARD_SCRIPT}；拒绝启动 {desc}")
                return False
            owner_start_ticks = _runtime.start_ticks(os.getpid())
            if owner_start_ticks is None:
                _runtime.push_log("err", "无法读取 GUI 进程身份（/proc starttime），拒绝启动受管进程")
                return False
            # 受管子进程必须经看门狗启动；没有降级为裸 launch 的路径。
            cmd = [sys.executable, GUARD_SCRIPT, str(os.getpid()),
                   str(owner_start_ticks), *cmd]
            # 读端另留一个 dup 给看门狗：进程退出后若有进程被保留（PCD 保存
            # 重试），保留组写日志时管道仍需有读者，否则首个 write 就 EPIPE/被
            # SIGPIPE——要保留的节点自己先死掉。
            out_r, out_w = os.pipe()
            os.set_inheritable(out_r, True)
            guard_env = dict(os.environ if env is None else env)
            guard_env["N01_GUARD_READ_FD"] = str(out_r)
            if key == "desk":
                desk_log, desk_log_path = self._open_desk_log()
            try:
                proc = subprocess.Popen(
                    cmd, stdout=out_w, stderr=subprocess.STDOUT,
                    start_new_session=True, env=guard_env, pass_fds=(out_r,))
            except Exception as exc:  # noqa: BLE001
                _runtime.push_log("err", f"启动 {desc} 失败: {exc}")
                if desk_log is not None:
                    try:
                        desk_log.close()
                    except OSError:
                        pass
                    self.active_desk_log_path = None
                for _fd in (out_r, out_w):
                    try:
                        os.close(_fd)
                    except OSError:
                        pass
                return False
            finally:
                try:
                    os.close(out_w)
                except OSError:
                    pass
            # start_new_session=True → 子进程自成会话组，pgid == pid。
            # 记下 pgid：父进程先死时仍能清理整组残余。
            try:
                pgid = os.getpgid(proc.pid)
            except ProcessLookupError:
                pgid = proc.pid
            item = {"proc": proc, "desc": desc, "pgid": pgid,
                    "desk_log": desk_log, "desk_log_path": desk_log_path}
            self.procs[key] = item
        _runtime.push_log("info", f"启动 {desc}: {' '.join(cmd)}")
        if desk_log_path is not None:
            _runtime.push_log("info", f"desk 完整日志落盘：{desk_log_path}")
        reader = os.fdopen(out_r, "r", encoding="utf-8", errors="replace")
        reader_thread = threading.Thread(
            target=self._reader, args=(key, proc, reader, desk_log, desk_log_path),
            daemon=True)
        item["reader_thread"] = reader_thread
        reader_thread.start()
        return True

    def _reader(self, key: str, proc: subprocess.Popen, reader,
                raw_log=None, raw_log_path: Path | None = None) -> None:
        recent_output = deque(maxlen=12)
        raw_io_failed = False
        last_flush = time.monotonic()
        try:
            for line in reader:
                # 必须先于 日志过滤/折叠写入，保留厂商退出时的完整 CTimeLogger。
                if raw_log is not None and not raw_io_failed:
                    try:
                        raw_log.write(time.strftime("[%Y-%m-%d %H:%M:%S] ") + line)
                        if time.monotonic() - last_flush >= 1.0:
                            raw_log.flush()
                            last_flush = time.monotonic()
                    except OSError as exc:
                        raw_io_failed = True
                        _runtime.push_log("warn", f"desk 完整日志写入失败：{exc}")
                log_line = line.rstrip()
                if log_line:
                    recent_output.append(log_line)
                    if _runtime.keep_line(log_line):
                        low = log_line.lower()
                        severity = "warn" if any(
                            marker in low for marker in ("[warn]", "warning", "dropping lidar",
                                                        "not able to use velocity")) else "info"
                        _runtime.push_log(severity, f"{key}| {log_line}")
        except Exception:  # noqa: BLE001
            pass
        finally:
            try:
                reader.close()
            except OSError:
                pass
            if raw_log is not None:
                try:
                    raw_log.flush()
                    raw_log.close()
                except OSError:
                    pass
                with self.lock:
                    if self.active_desk_log_path == str(raw_log_path):
                        self.active_desk_log_path = None
                _runtime.push_log("info", f"desk 完整日志落盘：{raw_log_path}（已关闭）")
        rc = proc.poll()
        _runtime.push_log("info" if rc == 0 else "warn", f"{key} 进程退出 rc={rc}")
        if key == 'execution':
            state = _runtime.get_state()
            with self.lock:
                item = self.procs.get(key)
                unexpected = bool(item and item['proc'] is proc)
            # Give the ROS subscriber thread a brief window to deliver the
            # terminal ARRIVED execution_status before classifying process exit.
            if unexpected:
                for _ in range(5):
                    with state.lock:
                        if state.motion_feedback.terminal:
                            break
                    time.sleep(0.1)
            arrived_by_log = (rc == 0 and any('Terminal state ARRIVED published' in ln for ln in recent_output))
            with state.lock:
                unfinished = not state.motion_feedback.terminal
                exec_arrived = (str(getattr(state.motion_feedback, 'state', '')).upper() == 'ARRIVED')
                if unexpected and unfinished:
                    state.motion_feedback.terminal = True
                    if arrived_by_log or exec_arrived:
                        state.motion_result = '已确认到达目标（执行器已安全退出）'
                        state.navigation_task.finish('ARRIVED', state.motion_result)
                        result, level = state.motion_result, 'info'
                    else:
                        detail = next((line for line in reversed(recent_output)
                                       if 'Error:' in line or 'Exception:' in line),
                                      recent_output[-1] if recent_output else '无进程输出')
                        state.motion_result = f'行驶失败：执行器退出 rc={rc}，未确认到达目标；原因：{detail}'
                        state.navigation_task.finish('FAILED', state.motion_result)
                        result, level = state.motion_result, 'err'
            if unexpected and unfinished:
                _runtime.publish_motion_events([dict(text=result, level=level, notify=True, terminal=True)])
        if key == "desk":
            with self.lock:
                item = self.procs.get(key)
                owns_current_desk = bool(item and item.get("proc") is proc)
            was_mapping = owns_current_desk and self.desk_mode in (
                "mapping", "fast_lio_mapping")
            # A deliberate FAST-LIO map switch may already have installed a new
            # desk by the time the old reader drains.  Never let that old reader
            # erase the new desk mode.
            if owns_current_desk:
                self.desk_mode = ""
            if was_mapping and self.running("bag"):
                _runtime.push_log("warn", "建图 desk 已退出；同步停止 bag 录制，避免孤儿录包")
                self.stop("bag")

    def start_bag(self) -> bool:
        """Start one ros2 bag recording for the mapping session."""
        if self.running("bag"):
            _runtime.push_log("warn", "已有 bag 录制在运行，拒绝重复启动")
            return False
        try:
            os.makedirs(MAPPING_BAG_DIR, exist_ok=True)
        except OSError as exc:
            _runtime.push_log("err", f"创建 bag 目录失败：{MAPPING_BAG_DIR}: {exc}")
            return False
        stamp = time.strftime("%Y%m%d_%H%M%S")
        path = os.path.join(MAPPING_BAG_DIR, f"bag_{stamp}")
        if os.path.exists(path):
            path = f"{path}_{os.getpid()}"
        cmd = ["ros2", "bag", "record", "-o", path, *MAPPING_BAG_TOPICS]
        ok = self._spawn("bag", cmd, f"bag 录制 {path}")
        if not ok:
            _runtime.push_log("err", "建图 bag 录制启动失败；不会继续启动建图 desk")
            return False
        # Catch an immediate rosbag2 startup failure before starting the desk.
        time.sleep(0.4)
        with self.lock:
            item = self.procs.get("bag")
            early_exit = bool(item and item["proc"].poll() is not None)
        if early_exit:
            _runtime.push_log("err", "bag 进程启动后立即退出；不会继续启动建图 desk")
            self.stop("bag")
            return False
        self.bag_path = path
        _runtime.push_log("ok", f"建图 bag 录制已启动：{path}")
        _runtime.push_log("info", "录制话题：" + " ".join(MAPPING_BAG_TOPICS))
        return True

    def deactivate_mapping(self, timeout: float = 60.0) -> tuple[bool, str]:
        """Ask mapping_lite_node to save the PCD, synchronously."""
        cmd = ["ros2", "service", "call",
               f"{MAP_NODE}/deactivate_mapping", "std_srvs/srv/Trigger", "{}"]
        try:
            cp = subprocess.run(cmd, capture_output=True, text=True,
                                timeout=timeout, check=False,
                                env=os.environ.copy())
        except subprocess.TimeoutExpired:
            return False, f"deactivate_mapping 超时 {timeout:.0f}s"
        except Exception as exc:  # noqa: BLE001
            return False, f"deactivate_mapping 异常：{type(exc).__name__}: {exc}"
        text = (cp.stdout or "") + (cp.stderr or "")
        ok = cp.returncode == 0 and (
            "success=True" in text or "success: true" in text.lower())
        return ok, text

    def save_fast_lio_map(self, timeout: float = 60.0) -> tuple[bool, str]:
        """Persist the configured FAST-LIO2 PCD before stopping its process."""
        cmd = ["ros2", "service", "call", "/n01/fast_lio/map_save",
               "std_srvs/srv/Trigger", "{}"]
        try:
            cp = subprocess.run(cmd, capture_output=True, text=True,
                                timeout=timeout, check=False,
                                env=os.environ.copy())
        except subprocess.TimeoutExpired:
            return False, f"FAST-LIO2 map_save 超时 {timeout:.0f}s"
        except Exception as exc:  # noqa: BLE001
            return False, f"FAST-LIO2 map_save 异常：{type(exc).__name__}: {exc}"
        output = (cp.stdout or "") + (cp.stderr or "")
        ok = cp.returncode == 0 and (
            "success=True" in output or "success: true" in output.lower())
        return ok, output

    def start_desk(self, mode: str, skip_rsp: bool = False, record_bag: bool = True) -> bool:
        # Robot description/TF are exclusively owned by the chassis desktop
        # launcher. SLAM modules must never spawn a second RSP.
        skip_rsp = True
        state = _runtime.get_state()
        if getattr(state, 'body_root_model_ready', None) is not True:
            _runtime.push_log('err', '拒绝启动：底盘模型尚未切换为机身根模型，或静态TF未收到；请从桌面入口重启底盘一次，清除旧的固定0.9m地面关系，再启动建图/定位。')
            return False
        # 节点图检查优先于本进程 自己的进程表，覆盖“外部终端已经启动”的情况。
        # 普查结果过期/不存在时拒绝：否则“图里有旧 desk”看不见，会叠出第二套。
        with state.lock:
            loc_up, map_up = state.loc_node_up, state.map_node_up
            census_at = state.census_at
        if not census_at or time.monotonic() - census_at > 15.0:
            _runtime.push_log("err", "节点普查结果不可用或已过期，拒绝启动 desk"
                              "（无法确认前置链是否已在运行）")
            return False
        if mode == "loc" and map_up:
            _runtime.push_log("err", "互斥阻止：mapping_lite_node 已在运行，不能同时启动定位")
            return False
        if mode == "mapping" and loc_up:
            _runtime.push_log("err", "互斥阻止：localization_lite_node 已在运行，不能同时启动建图")
            return False
        with self.lock:
            old = self.procs.get("desk")
            if old and old["proc"].poll() is None:
                _runtime.push_log("warn", f"已有 {old['desc']} 在运行，请先停止")
                return False
        # desk 前置链（互补滤波 / cloud_preprocessor / static TF / RSP）若已在图里，
        # 新 desk 会再起一套 → /imu/data、/livox/lidar/geo_filtered、/tf_static 双源。
        # 一律拦截：无论那是外部终端故意起的还是上次残留，再叠一套都只会制造
        # 双权威源；要起新的，先明确停掉旧的那一套（体检页单停 / 未托管残留检查）。
        with state.lock:
            rows = list(state.node_rows)
        fast_lio_residue = [r["name"] for r in rows
                            if r["name"] in FAST_LIO_NODES
                            and r.get("count", 0) > 0]
        if fast_lio_residue:
            _runtime.push_log("err", f"拒绝启动甲方 desk：FAST-LIO2 后端仍在运行 "
                            f"{fast_lio_residue}；请从原启动入口停止后再切换")
            return False
        residue = [r["name"] for r in rows
                   if r["name"] in DESK_CHAIN_NODES and r.get("count", 0) > 0
                   # 已选择由地盘 RSP 提供 TF 时，它的 robot_state_publisher 是预期存在的
                   and not (skip_rsp and r["name"] == "/robot_state_publisher")]
        orphans = [r["name"] for r in rows
                   if r["name"] in DESK_CHAIN_NODES and "孤儿" in r.get("state", "")
                   and not (skip_rsp and r["name"] == "/robot_state_publisher")]
        if orphans:
            # 父 launch 已死 = 确定的残留，再起一套必然双源，直接拒绝
            _runtime.push_log("err", f"拒绝启动 desk：检测到孤儿前置链残留 {orphans}"
                              f"（ppid=1，父 launch 已死）。"
                              f"先到“节点体检”页查看进程详情，确认来源后回到原启动终端 Ctrl+C；"
                              f"不会自动终止未托管进程")
            return False
        if residue:
            rsp_only = (residue == ["/robot_state_publisher"] and not skip_rsp)
            hint = ("图里的 robot_state_publisher 是地盘 hive2_driver 的。"
                    "请勾选“不启动 SLAM 的 RSP”，或先停掉地盘 RSP 再起 SLAM 自带 RSP。"
                    if rsp_only else
                    "先核对进程归属，并从原启动终端正常停止后再启动 desk。")
            _runtime.push_log("err", f"拒绝启动 desk：前置链节点已在位 {residue}，"
                              f"再起一套会让 /imu/data、/tf_static 出现双源。{hint}")
            return False
        launch = "localization_lite_desk.launch.py" if mode == "loc" else "mapping_lite_desk.launch.py"
        if mode == "loc":
            # One click starts desk + adapter + SCAN bridge so /body_pose and
            # /cloud (the navigation inputs) exist before navigation starts.
            # The helper sources ROS + vendor SLAM + this workspace; desk_guard
            # alone only has the vendor AMENT_PREFIX_PATH.
            cmd = ["bash", os.path.join(NAV_REPO, "scripts", "runtime", "start_localization_stack.sh")]
        else:
            cmd = ["bash", os.path.join(NAV_REPO, "scripts", "runtime", "start_localization_stack.sh"),
                   "slam_mode:=mapping"]
        if os.path.isfile(STATIC_TF_PARAMS):
            cmd.append(f"static_tf_params_file:={STATIC_TF_PARAMS}")
            _runtime.push_log("info", f"静态 TF 使用 N-01 参数：{STATIC_TF_PARAMS}")
        else:
            _runtime.push_log("warn", f"缺少静态 TF 覆盖文件：{STATIC_TF_PARAMS}；"
                              "desk 将使用厂商默认 auto-calibration")
        params_file = LOCALIZATION_PARAMS if mode == "loc" else MAPPING_PARAMS
        if os.path.isfile(params_file):
            key = "localization_params_file" if mode == "loc" else "mapping_params_file"
            cmd.append(f"{key}:={params_file}")
            _runtime.push_log("info", f"SLAM 参数使用统一雷达参考：{params_file}")
        else:
            _runtime.push_log("warn", f"缺少统一 SLAM 参数文件：{params_file}")
        if skip_rsp:
            # 甲方契约：传感器帧唯一定义在 quad_leg_description，
            # 由 hive2_driver 的 RSP 发布（机身根模型）；SLAM 自带的 3-link URDF 是 z=0.30。
            cmd.append("launch_robot_state_publisher:=false")
            _runtime.push_log("info", "已关闭 desk 自带 RSP：机身与雷达安装链由地盘 RSP 提供")
        desc = "定位 desk" if mode == "loc" else "建图 desk"
        if skip_rsp:
            desc += "（无自带 RSP）"
        if mode == "loc" and self.running("bag"):
            _runtime.push_log("err", "建图 bag 仍在录制；请先结束建图，再启动定位")
            return False
        bag_started = False
        if mode == "mapping" and record_bag:
            if not self.start_bag():
                return False
            bag_started = True
        # Set the intent before spawn so an immediate desk exit is still seen as
        # a mapping session by _reader and tears down the bag.
        self.desk_mode = mode
        ok = self._spawn("desk", cmd, desc)
        if not ok:
            self.desk_mode = ""
            if bag_started:
                _runtime.push_log("warn", "建图 desk 启动失败，停止同时启动的 bag 录制")
                self.stop("bag")
                self.bag_path = ""
        return ok

    def start_fast_lio(self, mode: str, saved_map_path: str,
                       fast_lio_map_path: str = DEFAULT_FAST_LIO_MAP,
                       record_bag: bool = True,
                       allow_navigation_nodes: bool = False) -> bool:
        """Start the repository-owned FAST-LIO2 backend through the same guard."""
        state = _runtime.get_state()
        if getattr(state, 'body_root_model_ready', None) is not True:
            _runtime.push_log('err', '拒绝启动：底盘模型仍有旧固定地面关系或TF未收到，请先从桌面入口重启底盘。')
            return False
        if mode not in ("loc", "mapping"):
            _runtime.push_log("err", f"未知 FAST-LIO2 模式：{mode}")
            return False
        if self.running("desk"):
            _runtime.push_log("warn", "已有建图定位后端在运行，请先停止后再切换")
            return False
        with state.lock:
            names = {r["name"] for r in state.node_rows}
            census_at = state.census_at
        if not census_at or time.monotonic() - census_at > 15.0:
            _runtime.push_log("err", "节点普查结果不可用或已过期，拒绝启动 FAST-LIO2")
            return False
        blocked_nodes = {
            LOC_NODE, MAP_NODE, "/n01/fast_lio/mapping",
            "/n01_fast_lio_relocalizer", "/n01_fast_lio_pose_adapter",
            "/n01_localization_adapter", "/n01_ground_reference", "/n01_live_scan_bridge",
        }
        if not allow_navigation_nodes:
            blocked_nodes.add('/scan_planner_node')
        conflicts = sorted(names & blocked_nodes)
        if conflicts:
            _runtime.push_log("err", f"拒绝启动 FAST-LIO2：发现其它建图定位后端 {conflicts}")
            return False
        map_out = os.path.abspath(os.path.expanduser(fast_lio_map_path))
        helper = os.path.join(NAV_REPO, "scripts", "runtime", "start_fast_lio_gui_backend.sh")
        if not os.path.isfile(helper):
            _runtime.push_log("err", f"FAST-LIO2 GUI 启动器缺失：{helper}")
            return False
        if mode == "loc":
            saved = os.path.abspath(os.path.expanduser(saved_map_path))
            if not os.path.isfile(saved):
                _runtime.push_log("err", f"FAST-LIO2 定位参考 PCD 不存在：{saved}")
                return False
            cmd = ["bash", helper, "localization",
                   f"saved_map_path:={saved}", f"fastlio_map_path:={map_out}"]
            desc = "FAST-LIO2 定位 + 适配器 + 导航桥接"
        else:
            # 'mapping' launches pose_adapter in operation_mode=mapping, publishing
            # /mapping_status and /robot_pose without /loc_status or the nav bridge.
            cmd = ["bash", helper, "mapping", f"map_file_path:={map_out}"]
            desc = "FAST-LIO2 建图"
            if record_bag and not self.start_bag():
                return False
        self.desk_mode = f"fast_lio_{mode}"
        self.fast_lio_map_path = map_out
        ok = self._spawn("desk", cmd, desc)
        if not ok:
            self.desk_mode = ""
            if mode == "mapping" and record_bag:
                self.stop("bag")
        return ok

    def start_rviz(self, mode: str) -> bool:
        profile = 'localization' if mode == 'loc' else 'mapping'
        config = os.path.join(NAV_REPO, 'rviz', f'n01_{profile}.rviz')
        if not os.path.isfile(config):
            _runtime.push_log('err', f'找不到 RViz 配置: {config}')
            return False
        return self._spawn('rviz', ['rviz2', '-d', config, '--ros-args',
                                   '-r', f'__node:=n01_{profile}_rviz'],
                           'RViz 定位视图' if mode == 'loc' else 'RViz 建图视图')

    def start_fast_lio_rviz(self) -> bool:
        config = os.path.join(NAV_REPO, "src", "n01_fast_lio", "rviz", "fast_lio.rviz")
        if not os.path.isfile(config):
            _runtime.push_log("err", f"找不到 FAST-LIO2 RViz 配置：{config}")
            return False
        return self._spawn("rviz", ["rviz2", "-d", config], "FAST-LIO2 RViz")

    def start_navigation_execution(self, speed: float = 0.4, cbf_enabled: bool = False, task_id: str = '', goal_xy=None, start_disabled=False, route=False, final_yaw=True, goal_yaw=None) -> bool:
        """Start the opt-in very-slow /cmd_vel path executor.

        只跟随经局部规划验证的统一路径，并使用原生四轮几何检查。
        局部路径无效时停车，不回退到尚未验证的全局参考。
        """
        task_id=task_id or 'motion_'+uuid.uuid4().hex
        speed = float(speed)
        if not math.isfinite(speed) or not .01<=speed<=1.0:
            _runtime.push_log('err','速度上限必须为0.01～1.0 m/s的有限数值');return False
        cmd = ["bash", os.path.join(NAV_REPO, "scripts", "runtime", "start_navigation_execution.sh"),
               "--ros-args", "-p", f"enabled:={str(not start_disabled).lower()}", "-p", f"task_id:={task_id}",
               "-p", f"cbf_enabled:={str(bool(cbf_enabled)).lower()}",
               "-p", f"max_speed_mps:={speed:.3f}",
               "-p", "max_yaw_rate_radps:=0.34",
               "-p", "max_accel_mps2:=0.25",
               "-p", f"require_final_yaw:={str(bool(route or final_yaw)).lower()}",
               "-p", f"follow_goal_updates:={str(route).lower()}"]
        if goal_xy is not None:
            cmd += ['-p','require_expected_goal:=true','-p',f'expected_goal_x:={float(goal_xy[0])}',
                    '-p',f'expected_goal_y:={float(goal_xy[1])}']
            if goal_yaw is not None and math.isfinite(float(goal_yaw)):
                cmd += ['-p','require_expected_goal_yaw:=true',
                        '-p',f'expected_goal_yaw:={float(goal_yaw)}']
        return self._spawn("execution", cmd,
                           f"导航控制（max {speed:.3f} m/s，SCAN闭环）")

    def start_nav_rviz(self) -> bool:
        if not os.path.isfile(NAV_RVIZ_CONFIG):
            _runtime.push_log("err", f"找不到导航 RViz 配置: {NAV_RVIZ_CONFIG}")
            return False
        return self._spawn("nav_rviz", ["rviz2", "-d", NAV_RVIZ_CONFIG, "--ros-args", "-r", "__node:=n01_navigation_rviz"],
                           "导航 RViz")

    def start_bridge(self) -> bool:
        return self._spawn("foxglove", ["ros2", "launch", "foxglove_bridge",
                                         "foxglove_bridge_launch.xml"],
                           "Foxglove Bridge")

    @staticmethod
    def _group_members(pgid: int) -> list[int]:
        members = []
        for entry in os.listdir("/proc"):
            if not entry.isdigit():
                continue
            pid = int(entry)
            try:
                with open(f"/proc/{pid}/stat", "rb") as fh:
                    raw = fh.read().decode("ascii", "replace")
                fields = raw.rsplit(") ", 1)[1].split()
                state, process_group = fields[0], int(fields[2])
                if process_group == pgid and state != "Z":
                    members.append(pid)
            except (OSError, IndexError, ValueError):
                continue
        return members

    @classmethod
    def _group_alive(cls, pgid: int) -> bool:
        return bool(cls._group_members(pgid))

    @staticmethod
    def _signal_group(pgid: int, sig) -> None:
        # 绝不向本进程 自己的进程组发信号
        try:
            if pgid == os.getpgid(0):
                return
        except ProcessLookupError:
            return
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            pass

    def stop(self, key: str) -> None:
        """停止自己拉起的子进程 —— 保证整组清空，而不是只看父进程。

        旧实现的残留路径：launch 父进程先退出时 `return` 直接跳过清理，
        组内子节点（例如互补滤波、cloud_preprocessor）会继续跑，下次再起 desk
        就叠出第二套 /imu/data、/livox/lidar/geo_filtered、/tf_static。
        """
        with self.lock:
            item = self.procs.get(key)
            if not item:
                if key == "desk":
                    with _runtime.get_state().lock:
                        _runtime.clear_fast_status_locked()
                _runtime.push_log("info", f"{key} 未在运行")
                return
            proc = item["proc"]
            pgid = item.get("pgid") or proc.pid
            self.procs.pop(key, None)
        desc = item["desc"]
        if proc.poll() is None:
            _runtime.push_log("info", f"发送 SIGINT 停止 {desc}（进程组 {pgid}）…")
            self._signal_group(pgid, signal.SIGINT)
            try:
                proc.wait(timeout=12)   # 看门狗内部最多等 8s 再 SIGKILL
            except subprocess.TimeoutExpired:
                _runtime.push_log("err", f"{desc} 12s 未退出，升级 SIGKILL")
        else:
            _runtime.push_log("warn", f"{desc} 父进程已退出（rc={proc.returncode}），"
                              f"检查进程组 {pgid} 是否有残留子节点")
        # 无论父进程在不在，都要确认整组确实空了
        if self._group_alive(pgid):
            _runtime.push_log("warn", f"{desc}: 进程组仍有活动成员，升级 SIGKILL")
            self._signal_group(pgid, signal.SIGKILL)
            deadline = time.monotonic() + 2.0
            while self._group_alive(pgid) and time.monotonic() < deadline:
                time.sleep(0.1)
        if self._group_alive(pgid):
            _runtime.push_log("err", f"{desc}: 进程组 {pgid} 仍有残留，请看“节点体检”页按节点停止")
        else:
            _runtime.push_log("ok", f"{desc}: 进程组 {pgid} 已清空")
        reader_thread = item.get("reader_thread")
        if (reader_thread is not None and reader_thread is not threading.current_thread()
                and reader_thread.is_alive()):
            reader_thread.join(timeout=2.0)
        if key == 'desk':
            with self.lock:
                # Do not erase a replacement desk installed concurrently after
                # this owned group was removed from the registry.
                if not self.procs.get('desk'):
                    self.desk_mode = ''
                    with _runtime.get_state().lock:
                        _runtime.clear_fast_status_locked()

    def stop_all(self) -> None:
        # Stop actuation first, then finalize rosbag2 before its backend exits.
        # All targets are managed process groups.
        for key in ("execution", "bag", "desk", "rviz", "nav_rviz", "foxglove"):
            self.stop(key)


_NAV_ACTION_LOCK = threading.Lock()


def run_navigation_lifecycle(action: str, timeout: float | None = None,
                              env_extra: dict | None = None) -> tuple[bool, str]:
    """通过统一 helper 调用导航仓库生命周期入口；不按 ROS 节点名全局 kill。"""
    helper = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "tools", "navigation_lifecycle.py")
    if not os.path.isfile(helper):
        return False, f"导航生命周期管理器缺失：{helper}"
    if timeout is None:
        # helper 的 start 是 stop(45)+status(20)+start(90) 三段串行，常规最坏 155 s，
        # 170 s 覆盖它；若某段真挂住，helper 自己的兜底再 +100 s（极端 255 s），
        # 此时外层杀掉 helper 后由下方 TimeoutExpired 分支再发一次全新 stop——
        # 与 stop 相同的二级升级，不会把 launch 留成孤儿。
        # stop：helper 自己的兜底路径最坏 45+100=145 s，若会话真挂住，
        # 外层在 75 s 杀掉 helper 、再由下方 TimeoutExpired 分支对同一仓库再发
        # 一次全新 stop（PID 文件幂等）即是设计内的二级升级，最终能停干净；
        # 所以 stop 预算刻意低于 145 s——让升级尽早发生，而不是把调用方卡到 145 s。
        timeout = {"start": 170.0, "stop": 75.0, "status": 30.0}.get(action, 60.0)
    if not _NAV_ACTION_LOCK.acquire(blocking=False):
        return False, "已有导航生命周期操作正在执行，请等待完成。"
    try:
        env = os.environ.copy()
        if env_extra:
            env.update({str(k): str(v) for k, v in env_extra.items()})
        cp = subprocess.run([sys.executable, helper, action, "--repo", NAV_REPO],
                            cwd=os.path.dirname(os.path.abspath(__file__)),
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, timeout=timeout, check=False,
                            env=env)
        output = cp.stdout[-24000:] + f"\nexit={cp.returncode}"
        try:
            log_dir = Path(os.environ.get("N01_RUNTIME_ROOT", str(Path(NAV_REPO).parent / "n01_runtime"))) / "logs"
            log_dir.mkdir(parents=True, exist_ok=True)
            log_path = log_dir / f"gui_navigation_{action}_{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns()}.log"
            log_path.write_text(cp.stdout + f"\nexit={cp.returncode}\n", encoding="utf-8")
            output += f"\n完整日志：{log_path}"
        except OSError as exc:
            output += f"\n日志落盘失败：{exc}"
        return cp.returncode == 0, output
    except subprocess.TimeoutExpired as exc:
        output = exc.stdout or ""
        if action=='status':
            return False,'导航状态查询超时；外部节点保持不变。'
        if isinstance(output, bytes):
            output = output.decode("utf-8", "replace")
        # 超时只杀掉了 helper 这个直接子进程；它下面可能在跑 ros2 launch。
        # 用仓库自己的 stop（经 PID 文件清理 launch 进程组）做兜底，
        # 而不是 killpg——nohup setsid 的 launch 在独立会话里，killpg 打不到。
        note = ""
        try:
            stop_cp = subprocess.run(
                [sys.executable, helper, "stop", "--repo", NAV_REPO],
                cwd=os.path.dirname(os.path.abspath(__file__)),
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, timeout=100.0, check=False, env=env)
            note = f"\n超时后已尝试 stop 清理 (exit={stop_cp.returncode})"
        except subprocess.TimeoutExpired:
            note = ("\n超时后 stop 清理本身超时；请用诊断页“查看停止计划/执行停止”"
                    "确认无残留后再重试")
        except Exception as stop_exc:  # noqa: BLE001
            note = f"\n超时后 stop 清理异常：{type(stop_exc).__name__}: {stop_exc}"
        return False, (str(output) + note
                       + f"\n导航 {action} 超时；请在终端执行 "
                         f"python3 {helper} status --repo {NAV_REPO}")
    except Exception as exc:  # noqa: BLE001
        return False, f"导航 {action} 异常：{type(exc).__name__}: {exc}"
    finally:
        _NAV_ACTION_LOCK.release()


class GlobalLifecycleManager:
    """Single orchestration point for managed SLAM visualization and N-01 navigation."""

    def __init__(self, proc_manager: ProcManager) -> None:
        self.proc_manager = proc_manager
        self._lock = threading.RLock()
        self._navigation_started_by_gui = False
        self._navigation_identity = None

    @staticmethod
    def _active_navigation_identity():
        root=Path(os.environ.get('N01_RUNTIME_ROOT',str(Path(NAV_REPO).parent/'n01_runtime')))
        try:
            pid=int((root/'runs/navigation/live_scan_launch.pid').read_text().strip())
            args=Path(f'/proc/{pid}/cmdline').read_bytes()
            ticks=_runtime.start_ticks(pid)
            if b'live_scan.launch.py' not in args or ticks is None:return None
            return pid,ticks
        except (OSError,ValueError):return None

    def navigation(self, action: str, timeout: float | None = None,
                   env_extra: dict | None = None) -> tuple[bool, str]:
        identity=self._active_navigation_identity()
        with self._lock:
            owned=(self._navigation_started_by_gui and self._navigation_identity==identity and identity is not None)
        if action=='start' and identity is not None:
            return False,'导航已在运行；仅监控，不停止或重启已有实例。请从其原启动入口管理。'
        if action=='start':
            state = _runtime.get_state()
            if state is not None:
                with state.lock:
                    census_at=state.census_at
                    external=any(r.get('name')=='/scan_planner_node' and r.get('count',0)>0
                                 for r in state.node_rows)
                if not census_at or time.monotonic()-census_at>15.:
                    return False,'节点监控尚未就绪，无法确认有无外部导航实例；请稍后手动重试。'
                if external:return False,'监测到外部导航节点，仅监控；请从其原启动入口管理。'
        if action=='stop' and not owned:
            return True,'当前 GUI 未持有该导航实例；保持外部导航不变。'
        ok, output = _runtime.run_navigation(action, timeout=timeout,
                                              env_extra=env_extra)
        with self._lock:
            if action == "start" and ok:
                self._navigation_started_by_gui = True
                self._navigation_identity = self._active_navigation_identity()
            elif action == "stop" and ok:
                self._navigation_started_by_gui = False
                self._navigation_identity = None
        return ok, output

    def stop_all(self) -> tuple[bool, str]:
        # Explicit operator action: stop N-01 through its own manager, then managed SLAM desk/viz.
        ok, output = self.navigation("stop", timeout=60.0)
        self.proc_manager.stop_all()
        return ok, output

    def shutdown(self) -> tuple[bool, str]:
        # Shutdown only stops navigation if this manager started it. An independently
        # launched navigation stack is left untouched unless the operator explicitly asks.
        with self._lock:
            owned_navigation = self._navigation_started_by_gui
        if owned_navigation:
            ok, output = self.navigation("stop", timeout=75.0)
        else:
            ok, output = True, "当前 GUI 未启动导航；独立导航实例保持不变。"
        self.proc_manager.stop_all()
        return ok, output

    def shutdown_navigation_only(self) -> tuple[bool, str]:
        """退出清理时只停导航栈，不动 desk/bag（PCD 保存失败时要保留写盘）。"""
        with self._lock:
            owned_navigation = self._navigation_started_by_gui
        if not owned_navigation:
            return True, "当前 GUI 未启动导航；独立导航实例保持不变。"
        return self.navigation("stop", timeout=75.0)


def fallback_stop_all(proc_manager: ProcManager, preserve: bool) -> None:
    if preserve:
        _runtime.push_log("warn", "建图 PCD 保存失败：desk/bag 已保留。请回持久终端执行 "
                         "`ros2 service call /mapping_lite_node/deactivate_mapping "
                         "std_srvs/srv/Trigger \"{}\"` 重试保存，确认 PCD 大小合理后"
                         "再手动停止 desk 与 bag")
        return
    proc_manager.stop_all()

