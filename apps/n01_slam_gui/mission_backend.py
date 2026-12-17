"""Route execution, localization and map processing for N01."""
import asyncio
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

import numpy as np
import yaml

from auto_relocalization import collect_tier1_candidates, extract_wall_slice_2d, global_scan_search_2d
from ground_model import estimate_ground
from localization_recovery import RecoveryGate
from motion_feedback import MotionFeedback
from teach_routes import map_identity
from n01_live_navigation.pose_policy import control_pose_fresh
from n01_live_navigation.calibration_store import save_map_ground
from n01_static_map.pcd_xyz import parse_pcd_xyz


@dataclass(frozen=True)
class MissionBackendRuntime:
    """Resolve shared services at call time and emit domain events."""
    get_state: Callable[[], Any]
    get_task: Callable[[], Any]
    get_processes: Callable[[], Any]
    get_worker: Callable[[], Any]
    repo_root: Path
    transform_path: str
    push_log: Callable[[str, str], None]
    route_status: Callable[[str], None]
    publish_motion_events: Callable[[list], None]
    active_backend: Callable[[], str]
    active_profile: Callable[[], Any]
    get_map_path: Callable[[], str]
    get_pose_store: Callable[[], Any]
    get_saved_route: Callable[[], dict | None]
    get_grid: Callable[[], Any]
    load_grid: Callable[[str], Any]
    report_candidate: Callable[[Any], str]
    report_localization: Callable[[str, str], None]
    notice: Callable[[str, str], None]


_runtime: MissionBackendRuntime
_AUTO_RELOC_STATE = {"running": False, "last_saved_s": 0.0}


def configure_mission_backend(runtime: MissionBackendRuntime) -> None:
    global _runtime
    _runtime = runtime


def _rpy_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    roll, pitch, yaw = map(math.radians, (roll_deg, pitch_deg, yaw_deg))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.asarray([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=np.float64)


def _load_lidar_to_base_extrinsic(path=None) -> tuple[np.ndarray, np.ndarray]:
    """Load calibrated lidar tilt and lidar->base translation with safe defaults."""
    defaults = dict(roll=-0.838236, pitch=10.326584, yaw=0.0,
                    translation_x=0.295, translation_y=0.0, translation_z=0.0)
    try:
        root = yaml.safe_load(Path(path or _runtime.transform_path).read_text(encoding="utf-8")) or {}
        params = root.get("static_tf_publisher_node", {}).get("ros__parameters", {})
        tilt = params.get("lidar_imu", {})
        for name in ("roll", "pitch", "yaw"):
            if name in tilt:
                defaults[name] = float(tilt[name])
        # Some deployments provide an explicit lidar/base section. Never take
        # lidar_imu's zero translation as the physical base offset.
        for section_name, section in params.items():
            normalized = str(section_name).lower()
            if (isinstance(section, dict) and "lidar" in normalized
                    and "base" in normalized):
                for name in ("roll", "pitch", "yaw", "translation_x",
                             "translation_y", "translation_z"):
                    if name in section:
                        defaults[name] = float(section[name])
                break
    except (OSError, TypeError, ValueError, yaml.YAMLError):
        pass
    rotation = _rpy_matrix(defaults["roll"], defaults["pitch"], defaults["yaw"])
    translation = np.asarray([defaults["translation_x"], defaults["translation_y"],
                              defaults["translation_z"]], dtype=np.float64)
    return rotation, translation


def transform_lidar_points_to_base(points, path=None) -> np.ndarray:
    """Apply the full calibrated lidar_link -> base_link rigid transform."""
    pts = np.asarray(points, dtype=np.float32)
    rotation, translation = _load_lidar_to_base_extrinsic(path)
    return (pts @ rotation.T + translation).astype(np.float32, copy=False)


class RoutePaused(RuntimeError):
    pass


async def _start_owned_motion(method,*args):
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    if TASK_STATE.switching or TASK_STATE.cancel:
        raise RuntimeError('任务正在结束，请等待停止完成')
    task_id=args[0] if len(args)==2 else args[2]
    with STATE.lock:STATE.navigation_task.begin_execution(task_id,time.monotonic())
    pending=asyncio.create_task(asyncio.to_thread(method,*args))
    TASK_STATE.pending_spawn=pending
    try:
        ok=await asyncio.shield(pending)
        if not ok:
            with STATE.lock:STATE.navigation_task.finish('FAILED','执行器启动失败')
        return ok
    finally:
        if pending.done() and TASK_STATE.pending_spawn is pending:
            TASK_STATE.pending_spawn=None


async def _stop_owned_motion(*, emergency: bool = False):
    TASK_STATE = _runtime.get_task()
    PROCS = _runtime.get_processes()
    pending=TASK_STATE.pending_spawn
    if pending is not None:
        if emergency:
            pending.cancel()
        else:
            try:await asyncio.shield(pending)
            except Exception as exc:_runtime.push_log('warn',f'启动任务未成功，继续清理：{exc}')
        if TASK_STATE.pending_spawn is pending:TASK_STATE.pending_spawn=None
    await asyncio.to_thread(PROCS.stop,'execution')


class RouteLocalizationWait(RuntimeError):
    pass


async def _await_route_stable():
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    PROCS = _runtime.get_processes()
    gate=RecoveryGate(timeout_s=30.)
    goal_seq=STATE.goal_seq
    _runtime.push_log('info','等待定位连续稳定：至少1.2秒及4次新位姿；期间不启动运动')
    _runtime.route_status('等待定位稳定，机器人保持停车')
    with STATE.lock:STATE.motion_result='路线等待定位连续稳定，保持停车；稳定后自动重新检查并规划'
    while True:
        if STATE.goal_seq!=goal_seq:raise RuntimeError('等待定位期间目标被更改')
        if PROCS.running('execution'):
            f=dict(TASK_STATE.feedback)
            if f.get('state') in ('MANUAL_OVERRIDE','ESTOP'):
                raise RoutePaused(f'{f["state"]}：等待期间已手动接管或急停')
            if time.monotonic()-f.get('received_at',0)>3:
                raise RoutePaused('等待定位期间执行反馈中断')
        try:
            _route_live();fresh=True
        except RouteLocalizationWait:
            fresh=False
        with STATE.lock:revision=(getattr(STATE,'control_pose_revision',0) if _route_uses_prediction() else STATE.pose_revision)
        result=gate.update(time.monotonic(),fresh,revision)
        if result=='ready':
            _runtime.push_log('ok','定位连续稳定，重新检查当前站点并规划')
            return
        if result=='timeout':
            raise RoutePaused('30秒内定位未恢复稳定，保留站点，请检查定位后手动继续')
        await asyncio.sleep(.1)


async def _hold_route_for_localization(reason):
    TASK_STATE = _runtime.get_task()
    PROCS = _runtime.get_processes()
    WORKER = _runtime.get_worker()
    _runtime.push_log('warn',str(reason)+'；停驶等待定位稳定，暂不结束路线')
    if PROCS.running('execution'):
        began=time.monotonic()
        while True:
            if TASK_STATE.pause:raise RoutePaused('用户暂停')
            if TASK_STATE.cancel:raise RuntimeError('路线已由用户取消')
            WORKER.hold_route_motion()
            f=dict(TASK_STATE.feedback)
            if f.get('state') in ('MANUAL_OVERRIDE','ESTOP'):
                raise RoutePaused(f'{f["state"]}：等待期间已手动接管或急停')
            if f.get('received_at',0)>=began and f.get('state') in ('DISABLED','ARRIVED','SESSION_COMPLETE'):
                break
            if time.monotonic()-began>2:
                raise RoutePaused('2秒内未确认执行器停驶，已取消自动恢复')
            await asyncio.sleep(.1)
    await _await_route_stable()
    await asyncio.to_thread(PROCS.stop,'execution')


def _check_route_binding():
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    binding=TASK_STATE.binding
    if not binding:return
    path,assets=binding
    with STATE.lock:current=str(STATE.loc.get('map_path',''))
    if Path(current).resolve()!=Path(path).resolve():raise RuntimeError('运行期间地图已切换')
    for filename,size,mtime in assets:
        info=Path(filename).stat()
        if (info.st_size,info.st_mtime_ns)!=(size,mtime):raise RuntimeError('运行期间地图或模型文件已变化')


def _check_route_goal_gate(goal_id):
    STATE = _runtime.get_state()
    with STATE.lock:
        gate = STATE.goal_status
        if gate.get("goal_id") != goal_id or gate.get("last_goal_accepted") is not False:
            return
        reason = gate.get("reason")
    from navigation_flow import describe_domain
    raise RoutePaused(f"本站目标未受理：{describe_domain(reason, {'stage': 'goal_gate'})}")


async def _wait_route_motion(task_id,target,phase,token=None):
    # The controller owns physical validity/arrival; the runner checks task identity,
    # explicit operator actions and feedback transport. No second pose veto here.
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    PROCS = _runtime.get_processes()
    began=time.monotonic()
    goal_id=STATE.plan_goal_ns
    while True:
        if TASK_STATE.pause:raise RoutePaused('用户暂停')
        if TASK_STATE.cancel:raise RuntimeError('用户取消')
        _check_route_binding()
        if token is not None and STATE.goal_seq!=token:raise RuntimeError('运行目标已更改')
        _check_route_goal_gate(goal_id)
        f=dict(TASK_STATE.feedback);now=time.monotonic()
        if f.get('task_id')==task_id and f.get('goal_id')==goal_id:
            if f.get('state')=='ARRIVED':
                with STATE.lock:
                    STATE.clear_path_display()
                return
            if f.get('state')in('MANUAL_OVERRIDE','ESTOP'):
                from navigation_flow import describe
                label='手动接管' if f['state']=='MANUAL_OVERRIDE' else '急停'
                raise RoutePaused(f'{label}：{describe(f.get("reason",""))}')
            if f.get('state')in('GOAL_CHANGED','FAILED'):
                from navigation_flow import describe
                raise RuntimeError(describe(f.get('reason')) if f.get('reason') else '执行已结束')
        if now-began>3 and now-f.get('received_at',0)>3:raise RuntimeError('执行反馈中断，无法确认运动状态')
        if not PROCS.running('execution'):raise RuntimeError('控制器提前退出')
        await asyncio.sleep(.1)


async def _start_route_motion_when_ready(task_id,token=None,executor_authority=False):
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    PROCS = _runtime.get_processes()
    WORKER = _runtime.get_worker()
    began=time.monotonic()
    goal_id=STATE.plan_goal_ns
    while True:
        if TASK_STATE.pause:raise RoutePaused('用户暂停')
        if TASK_STATE.cancel:raise RuntimeError('路线已由用户取消')
        if token is not None and STATE.goal_seq!=token:raise RuntimeError('运行目标已更改')
        if executor_authority:
            _check_route_goal_gate(goal_id)
        if not PROCS.running('execution'):raise RuntimeError('执行器在初始化期间退出')
        f=dict(TASK_STATE.feedback)
        if f.get('task_id')==task_id:
            if f.get('state') in ('MANUAL_OVERRIDE','ESTOP'):
                raise RoutePaused(f'启动期间 {f["state"]}')
            if f.get('state')=='DISABLED' and time.monotonic()-f.get('received_at',0)<1:
                if not executor_authority or (f.get('goal_id') == goal_id and f.get('start_ready') is True):break
        if time.monotonic()-began>180:
            raise RoutePaused('控制器在180秒内未获得有效执行依据；保持未启用，保留站点')
        await asyncio.sleep(.1)
    # No commands can be emitted before construction and observer discovery finish.
    if not executor_authority:
        await _await_route_stable()
        _route_live()
    if token is not None and STATE.goal_seq!=token:raise RuntimeError('运行目标已更改')
    WORKER.set_route_enabled(True)
    _runtime.push_log('info',f'执行器已就绪且定位稳定，启用本次任务 {task_id}')


def _route_uses_prediction():
    STATE = _runtime.get_state()
    return isinstance(getattr(STATE,'readiness',{}).get('pose_prediction'),dict)


def _route_live():
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    if TASK_STATE.pause:
        raise RoutePaused('用户暂停')
    if TASK_STATE.cancel:
        raise RuntimeError('路线已由用户取消')
    with STATE.lock:
        loc=dict(STATE.loc);pose=STATE.pose
        stamp_age_at_rx=STATE.pose_stamp_age_at_rx
    if (loc.get('session') != 'tracking' or loc.get('reloc_ok') is not True
            or loc.get('map_loaded') is not True):
        raise RuntimeError(f'定位失效：session={loc.get("session")} reloc_ok={loc.get("reloc_ok")}')
    pose_age=STATE.age_of('pose')
    status_age=STATE.age_of('loc_status')
    stamp_age=None if stamp_age_at_rx is None or pose_age is None else stamp_age_at_rx+pose_age
    # Only the bridge's bounded, timestamp-aware prediction may replace the raw
    # route pose. Never relabel the old SLAM pose as a fresh measurement.
    if _route_uses_prediction():
        bridge_age=STATE.age_of('readiness')
        bridge=getattr(STATE,'readiness',{})
        if (bridge_age is None or bridge_age>.75 or
                bridge.get('status')!='LIVE_SCAN_INPUTS_READY' or
                bridge.get('body_pose_live_fresh') is not True):
            raise RouteLocalizationWait('预测位姿链路未就绪或过期，等待稳定')
        pose=getattr(STATE,'control_pose',None)
        pose_age=STATE.age_of('body_pose')
        at_rx=getattr(STATE,'control_pose_stamp_age',None)
        stamp_age=None if at_rx is None or pose_age is None else at_rx+pose_age
        status_age=bridge_age
    valid_control = (control_pose_fresh(stamp_age,pose_age) if _route_uses_prediction()
                     else pose_age is not None and pose_age<=.5 and stamp_age is not None and -.2<=stamp_age<=.8)
    if (pose is None or not valid_control
            or status_age is None or status_age>1.5):
        detail=lambda age:'无数据' if age is None else f'{age:.3f}s'
        raise RouteLocalizationWait(f'等待定位：接收间隔={detail(pose_age)}（限0.500s），'
                                    f'位姿年龄={detail(stamp_age)}（预测控制位姿限0.400s），'
                                    f'状态间隔={detail(status_age)}（限1.500s）')
    binding=TASK_STATE.binding
    if binding:
        if str(loc.get('map_path',''))!=binding[0]:
            raise RuntimeError('运行期间地图已切换')
        for path,size,mtime in binding[1]:
            info=Path(path).stat()
            if (info.st_size,info.st_mtime_ns)!=(size,mtime):
                raise RuntimeError('运行期间地图或安装模型文件已改变')
    return str(loc.get('map_path','')),pose


async def _execute_recorded_route(route,context,speed):
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    PROCS = _runtime.get_processes()
    WORKER = _runtime.get_worker()
    from teach_routes import validate,execution_points
    path,_=_route_live()
    identity=await asyncio.to_thread(map_identity,path,_runtime.repo_root/'config/n01_sensor_geometry.json')
    validate(route,identity)
    files=[path, str(_runtime.repo_root/'config/n01_sensor_geometry.json')]
    TASK_STATE.binding=(path,[(p,Path(p).stat().st_size,Path(p).stat().st_mtime_ns)for p in files])
    points=execution_points(route)
    task_id='route_'+uuid.uuid4().hex
    started=False
    for index in range(context['index'],len(points)):
        context['index']=index;target=points[index]
        if TASK_STATE.cancel:raise RuntimeError('用户取消')
        if TASK_STATE.pause:raise RoutePaused('用户暂停')
        current=await asyncio.to_thread(map_identity,path,_runtime.repo_root/'config/n01_sensor_geometry.json')
        validate(route,current)
        label=f'{index+1}/{len(points)} {target["name"]}'
        _runtime.route_status('路线运行：'+label);_runtime.push_log('info','路线运行：'+label)
        # Always use the original recorded pose. Controller translates, aligns
        # final heading and confirms measured stop; no separate rotation process.
        WORKER.request_goal(target['x'],target['y'],target['yaw'],'map')
        token=STATE.goal_seq
        with STATE.lock:
            STATE.navigation_task.begin_execution(task_id,time.monotonic())
            STATE.motion_feedback=MotionFeedback()
        if not started:
            TASK_STATE.feedback={}
            ok=await _start_owned_motion(PROCS.start_navigation_execution,speed,False,task_id,None,True,True)
            if not ok:raise RuntimeError('导航控制器启动失败')
            await _start_route_motion_when_ready(task_id,token,executor_authority=True)
            started=True
        await _wait_route_motion(task_id,target,'translate',token)
        _runtime.push_log('ok','到达并完成朝向、停车确认：'+label)
        remaining=target['wait_s'] if context['remaining_wait'] is None else context['remaining_wait']
        end=time.monotonic()+remaining
        while time.monotonic()<end:
            if TASK_STATE.pause:raise RoutePaused('用户暂停')
            if TASK_STATE.cancel:raise RuntimeError('用户取消')
            _check_route_binding()
            context['remaining_wait']=max(0.,end-time.monotonic())
            if TASK_STATE.feedback.get('state')in('MANUAL_OVERRIDE','ESTOP'):raise RoutePaused('停留期间手动接管或急停')
            await asyncio.sleep(.1)
        context['remaining_wait']=None;context['index']=index+1
    return len(points)


async def _run_route_mission(route,context,speed):
    STATE = _runtime.get_state()
    TASK_STATE = _runtime.get_task()
    with STATE.lock:
        STATE.motion_result='路线执行中：先到起点，再按站点顺序移动'
    message='';success=False;paused=False
    try:
        await _await_route_stable()
        while True:
            try:
                count=await _execute_recorded_route(route,context,speed)
                success=True;message=f'路线完成：{route["name"]}，已依次到达{count}个站点'
                break
            except RouteLocalizationWait as exc:
                await _hold_route_for_localization(exc)
    except RoutePaused as exc:
        paused=True;message=f'路线已暂停：{exc}；保留当前站点，继续后重新检查并规划'
    except asyncio.CancelledError:
        message='路线已取消：执行会话关闭；未跳过当前站点'
        raise
    except (RuntimeError,ValueError,OSError,KeyError) as exc:
        message=f'路线结束：{exc}；未跳过失败站点'
    finally:
        await _stop_owned_motion()
        TASK_STATE.active=False
        TASK_STATE.binding=None
        if not paused:TASK_STATE.context=None
        if TASK_STATE.task is asyncio.current_task():TASK_STATE.task=None
        with STATE.lock:
            STATE.motion_result=message
            STATE.navigation_task.finish('ARRIVED' if success else ('PAUSED' if paused else ('CANCELLED' if TASK_STATE.cancel else 'FAILED')),message)
            STATE.motion_feedback.terminal=True
        _runtime.route_status(message)
        _runtime.push_log('ok' if success else 'err',message)
        if not paused:_runtime.publish_motion_events([dict(text=message,level='ok' if success else 'err',notify=True,terminal=True)])


def _fast_lio_status_text(status: dict) -> str:
    state = str(status.get("state") or "WAITING")
    fitness = status.get("fitness")
    rmse = status.get("inlier_rmse")
    fit_text = "—" if fitness is None else f"{float(fitness) * 100:.1f}%"
    rmse_text = "—" if rmse is None else f"{float(rmse) * 100:.1f} cm"
    return f"{state} · 重合率 {fit_text} · RMSE {rmse_text}"


async def _wait_for_fast_lio_valid(timeout_s: float, since: float = 0.0) -> dict | None:
    STATE = _runtime.get_state()
    deadline = time.monotonic() + max(0.3, float(timeout_s))
    while time.monotonic() < deadline:
        with STATE.lock:
            status = dict(getattr(STATE, "fast_lio_relocalization", {}) or {})
        if (bool(status.get("valid"))
                and float(status.get("received_at", 0.0) or 0.0) >= since):
            return status
        await asyncio.sleep(0.10)
    return None


async def _capture_body_scan_2d(timeout_s: float = 1.5) -> np.ndarray:
    """Capture one fresh sensor-frame lidar scan on demand (zero steady-state overhead)."""
    STATE = _runtime.get_state()
    with STATE.lock:
        STATE.auto_reloc_scan_xyz = None
        STATE.auto_reloc_scan_frame = ""
        STATE.auto_reloc_capture_scan = True
    deadline = time.monotonic() + timeout_s
    xyz = None
    frame = ""
    try:
        while time.monotonic() < deadline:
            with STATE.lock:
                if STATE.auto_reloc_scan_xyz is not None:
                    xyz = STATE.auto_reloc_scan_xyz
                    frame = STATE.auto_reloc_scan_frame
                    break
            await asyncio.sleep(0.08)
    finally:
        with STATE.lock:
            STATE.auto_reloc_capture_scan = False
    if xyz is None or len(xyz) == 0:
        return np.zeros((0, 2), dtype=np.float32)
    pts = np.asarray(xyz, dtype=np.float32).copy()
    # Raw captures are in the lidar/livox frame. Apply the complete calibrated
    # rigid transform before extracting the base-frame wall slice.
    if "lidar" in frame.lower() or "livox" in frame.lower() or not frame:
        pts = transform_lidar_points_to_base(pts)
    return extract_wall_slice_2d(pts, z_min=-0.45, z_max=1.35)


async def _ensure_relocalization_session(
    feedback_cb, *, after_load: bool, timeout_s: float = 3.5,
) -> tuple[bool, str]:
    """Start native full-map search unless the session is already active."""
    STATE = _runtime.get_state()
    WORKER = _runtime.get_worker()
    with STATE.lock:
        loc0 = dict(STATE.loc)
    session = str(loc0.get("session", "") or "").strip().lower()
    if session == "relocalization" or (after_load and session == "tracking"):
        return True, session

    if not _runtime.active_profile().has_vendor_services:
        return False, "FAST-LIO2 使用自研重定位"
    svc_key = "enter_relocalization" if session == "tracking" else "activate_localization"
    svc_label = "进入重定位" if svc_key == "enter_relocalization" else "开始重定位"
    feedback_cb(f"当前定位会话为「{session or 'idle'}」，正在自动{svc_label}…", "warning")

    loop = asyncio.get_running_loop()
    done: asyncio.Future = loop.create_future()

    def _on_svc(ok: bool, text: str) -> None:
        def _finish() -> None:
            if not done.done():
                done.set_result((bool(ok), str(text or "")))
        loop.call_soon_threadsafe(_finish)

    WORKER.call_service(svc_key, f"自动{svc_label}", _on_svc)
    try:
        ok, text = await asyncio.wait_for(done, timeout=max(1.0, float(timeout_s)))
    except asyncio.TimeoutError:
        return False, f"自动{svc_label}服务超时（>{timeout_s:.1f}s），请检查定位节点状态。"
    if not ok:
        return False, f"自动{svc_label}失败：{text}"

    deadline = time.monotonic() + max(0.5, float(timeout_s))
    while time.monotonic() < deadline:
        with STATE.lock:
            cur_session = str(STATE.loc.get("session", "") or "").strip().lower()
        if cur_session == "relocalization" or (session != "tracking" and cur_session == "tracking"):
            return True, cur_session
        await asyncio.sleep(0.10)
    return False, f"已调用{svc_label}但未进入重定位会话（当前：{cur_session or 'unknown'}），请检查地图是否已加载。"


def _saved_pose_candidates(path, route):
    """Only include stations bound to this map and sensor geometry."""
    stations = ()
    if route:
        try:
            identity = map_identity(path, _runtime.repo_root / "config/n01_sensor_geometry.json")
        except OSError:
            identity = None
        if identity and route.get("map") == identity:
            stations = route.get("points", ())
    return collect_tier1_candidates(path, _runtime.get_pose_store(), stations)


async def run_auto_relocalization(auto_enter_tracking: bool = True, *, after_load: bool = False) -> bool:
    """Dispatch search. Engines own tracking transitions, auto_enter_tracking is kept for callers."""
    STATE = _runtime.get_state()
    PROCS = _runtime.get_processes()
    WORKER = _runtime.get_worker()
    if _AUTO_RELOC_STATE["running"]:
        _runtime.notice("自动重定位正在运行中…", "info")
        return False
    if PROCS.desk_mode in ("mapping", "fast_lio_mapping") and PROCS.running("desk"):
        _runtime.notice("请先结束建图，再启动定位并重定位", "info")
        return False
    if not STATE.ros_ready:
        _runtime.notice("ROS 未连接，无法自动重定位", "error")
        return False

    _AUTO_RELOC_STATE["running"] = True
    try:
        def _safe_notify(msg: str, level: str) -> None:
            try:
                _runtime.notice(msg, level)
            except RuntimeError:
                pass

        def _feedback(msg: str, level: str = "warning") -> None:
            _runtime.report_localization(msg, level)
            _runtime.push_log("info", msg)

        def _send_cand(cand) -> None:
            frame = _runtime.report_candidate(cand)
            WORKER.request_initialpose(cand.x, cand.y, cand.yaw, frame)

        async def _verify_candidates(candidates):
            for idx, cand in enumerate(candidates, 1):
                _feedback(
                    f"FAST-LIO2 候选 {idx}/{len(candidates)}：({cand.x:.2f}, {cand.y:.2f}, "
                    f"{math.degrees(cand.yaw):.0f}°)，等待 ICP 验证…")
                sent_at = time.monotonic()
                _send_cand(cand)
                locked = await _wait_for_fast_lio_valid(2.5, since=sent_at)
                if locked is not None:
                    msg = "FAST-LIO2 自动重定位成功：" + _fast_lio_status_text(locked)
                    _feedback(msg, "success")
                    _safe_notify(msg, "success")
                    return True
            return False

        if _runtime.active_backend() == "fast_lio":
            with STATE.lock:
                fast_status = dict(getattr(STATE, "fast_lio_relocalization", {}) or {})
            if bool(fast_status.get("valid")):
                msg = "FAST-LIO2 定位已锁定：" + _fast_lio_status_text(fast_status)
                _feedback(msg, "success")
                _safe_notify(msg, "success")
                return True

            state = str(fast_status.get("state") or "WAITING")
            with STATE.lock:
                active_path = str(STATE.loc.get("map_path") or "").strip()
            map_path = active_path or _runtime.get_map_path()
            if active_path:
                candidates = await asyncio.to_thread(
                    _saved_pose_candidates, active_path, _runtime.get_saved_route())
                if await _verify_candidates(candidates):
                    return True
            _feedback(f"FAST-LIO2 尚未锁定（{state}），启动占据栅格全图粗匹配…")
            base_layer = _runtime.get_grid()
            if base_layer is None and map_path and os.path.isfile(map_path):
                try:
                    base_layer, _ = await asyncio.to_thread(_runtime.load_grid, map_path)
                except Exception:
                    base_layer = None
            if base_layer is None:
                with STATE.lock:
                    base_layer = getattr(STATE, "global_grid", None) or getattr(STATE, "ref_grid", None)
            scan_xy = await _capture_body_scan_2d(1.5)
            if base_layer is None:
                msg = "FAST-LIO2 自动重定位缺少地图占据栅格，请手动指定初始位姿。"
                _feedback(msg, "error")
                _safe_notify(msg, "warning")
                return False
            if len(scan_xy) < 16:
                msg = "未收到足够 FAST-LIO2 机体系激光点云，请检查点云链路或手动指定初始位姿。"
                _feedback(msg, "error")
                _safe_notify(msg, "warning")
                return False
            grid_data, ox, oy, ores = base_layer[:4]
            res = await asyncio.to_thread(
                global_scan_search_2d, grid_data, float(ox), float(oy), float(ores), scan_xy)
            if res.ambiguous:
                msg = (f"FAST-LIO2 粗匹配存在走廊/环境歧义（{res.best_inlier*100:.0f}% vs "
                       f"{res.second_distinct_inlier*100:.0f}%），请手动指定初始位姿。")
                _feedback(msg, "error")
                _safe_notify(msg, "warning")
                return False
            if await _verify_candidates(res.candidates):
                return True
            msg = "FAST-LIO2 候选均未通过 ICP，请移动 1–2 米或手动指定初始位姿。"
            _feedback(msg, "error")
            _safe_notify(msg, "warning")
            return False

        ready_reloc, reloc_detail = await _ensure_relocalization_session(_feedback, after_load=after_load)
        if not ready_reloc:
            _feedback(reloc_detail, "error")
            _safe_notify(reloc_detail, "error")
            return False

        if reloc_detail == "tracking":
            _feedback("定位引擎已进入跟踪", "success")
        else:
            _feedback("已由定位引擎执行全图自动重定位，收敛后自动进入跟踪…")
        return True
    except Exception as exc:  # noqa: BLE001
        err_msg = f"自动重定位异常：{type(exc).__name__}: {exc}"
        _runtime.report_localization(err_msg, "error")
        _runtime.push_log("err", err_msg)
        try:
            _runtime.notice(err_msg, "error")
        except RuntimeError:
            pass
        return False
    finally:
        _AUTO_RELOC_STATE["running"] = False


def _finalize_saved_map_pcd(src_pcd_path: str, saved_xy, saved_body_z,
                              *, slam_tracking_frame: str = 'lidar_link',
                              archive_dir: Path | None = None,
                              archive_prefix: str = '',
                              clean_pcd: bool = False,
                              clean_voxel_m: float | None = None):
    """Archive a saved mapping PCD into its own subfolder, fit ground, and export 2D grid."""
    src_pcd = Path(src_pcd_path)
    if archive_dir is not None and archive_prefix:
        stem = f"{archive_prefix}_{time.strftime('%Y%m%d_%H%M%S')}"
        bundle_dir = archive_dir / stem
        bundle_dir.mkdir(parents=True, exist_ok=True)
        dst_pcd = bundle_dir / f"{stem}.pcd"
        try:
            shutil.copy2(str(src_pcd), str(dst_pcd))
            src_pcd = dst_pcd
        except OSError as exc:
            _runtime.push_log('warn', f'PCD 归档到独立子目录失败，保留原路径：{exc}')
    elif src_pcd.parent.name != src_pcd.stem:
        bundle_dir = src_pcd.parent / src_pcd.stem
        bundle_dir.mkdir(parents=True, exist_ok=True)
        dst_pcd = bundle_dir / src_pcd.name
        try:
            shutil.move(str(src_pcd), str(dst_pcd))
            src_pcd = dst_pcd
        except OSError as exc:
            _runtime.push_log('warn', f'PCD 归档到独立子目录失败，保留原路径：{exc}')
    path = str(src_pcd)
    pcd_cleaning = None
    if clean_pcd:
        try:
            cleaner = _runtime.repo_root / 'scripts' / 'clean_map_pcd.py'
            cmd = [sys.executable, str(cleaner), '--pcd', path]
            if clean_voxel_m is not None:
                cmd.extend(['--voxel', str(clean_voxel_m)])
            cp_clean = subprocess.run(
                cmd,
                cwd=str(_runtime.repo_root), capture_output=True, text=True,
                timeout=120, check=False)
            if cp_clean.returncode == 0:
                try:
                    pcd_cleaning = json.loads((cp_clean.stdout or "").strip())
                    if not isinstance(pcd_cleaning, dict):
                        pcd_cleaning = None
                except (TypeError, ValueError):
                    pcd_cleaning = None
                _runtime.push_log('ok', f'建图点云已自动去噪清洗（动态鬼影/飞点/玻璃反射）：{(cp_clean.stdout or "").strip()}')
            else:
                _runtime.push_log('warn', '点云自动去噪失败（保留原图）：' + ((cp_clean.stdout or '') + (cp_clean.stderr or ''))[-600:])
        except (OSError, subprocess.TimeoutExpired) as exc:
            _runtime.push_log('warn', f'点云自动去噪异常（保留原图）：{exc}')
    ground_model = None
    ref_xy = saved_xy if saved_xy is not None else (0.0, 0.0)
    try:
        points = np.column_stack(parse_pcd_xyz(path))
        plane = estimate_ground(points, ref_xy, 6.0, body_z=saved_body_z)
        profile = save_map_ground(path, vars(plane), ref_xy)
        geometry = json.loads((_runtime.repo_root / 'config/n01_sensor_geometry.json').read_text())
        metadata = {'schema': 'n01.map_metadata.v1', 'map_frame': 'map',
                    'slam_tracking_frame': slam_tracking_frame, 'body_frame': 'base_link',
                    'ground_reference': 'dynamic_plane_projection',
                    'ground': profile, 'sensor_geometry': geometry}
        if pcd_cleaning is not None:
            metadata['pcd_cleaning'] = pcd_cleaning
        Path(path + '.n01.json').write_text(json.dumps(metadata, indent=2, ensure_ascii=False))
        ground_model = (plane, ref_xy)
    except (ValueError, OSError, KeyError) as exc:
        _runtime.push_log('warn', f'地图已保存，但地面配置未自动完成：{exc}；定位后需同步地面')
    # Offline artifact: same stem as the PCD, in occupancy_grid_maps/<stem>/.
    # The exporter reads this PCD's saved ground profile and performs
    # reachability flood fill; it never feeds back into localization.
    try:
        script = _runtime.repo_root / 'scripts' / 'export_occupancy_grid.py'
        cp = subprocess.run(
            [sys.executable, str(script), '--pcd', path],
            cwd=str(_runtime.repo_root), capture_output=True, text=True,
            timeout=120, check=False)
        if cp.returncode == 0:
            stem = Path(path).stem
            _runtime.push_log('ok', f'同名栅格地图已保存：occupancy_grid_maps/{stem}/{stem}.pgm')
        else:
            _runtime.push_log('warn', '栅格地图导出失败：' + ((cp.stdout or '') + (cp.stderr or ''))[-1200:])
    except (OSError, subprocess.TimeoutExpired) as exc:
        _runtime.push_log('warn', f'栅格地图导出异常：{exc}')
    return path, ground_model


def _finalize_vendor_map(text, saved_xy, saved_body_z):
    # Only use the path returned by this session's save service.
    paths = [p for p in re.findall(r"(/[^\s'\"]+\.pcd)", text) if os.path.isfile(p)]
    if not paths:
        _runtime.push_log('warn', '地图已保存，但未取得精确PCD路径；定位后请选新地图并同步地面')
        return None
    return _finalize_saved_map_pcd(paths[-1], saved_xy, saved_body_z,
                                   clean_pcd=True, clean_voxel_m=0.0)


def _fit_nav_ground(path, pose):
    plane, xy = _fit_navigation_plane(path, pose)
    return float(plane.height(*xy))


def _fit_navigation_plane(path, pose):
    STATE = _runtime.get_state()
    with STATE.lock:
        body_z = STATE.pose_z
        model=STATE.robot_projection;tilt=STATE.body_tilt
        joints={k:v for k,v in STATE.projection_joints.items() if time.monotonic()-STATE.projection_joint_times.get(k,0)<.5}
    if (pose is None or body_z is None or not math.isfinite(body_z)
            or STATE.age_of('pose') is None or STATE.age_of('pose') > 1.5):
        raise ValueError('定位位姿未就绪或已过期，无法选择地面拟合区域')
    xy = pose[:2]
    if not path or not os.path.isfile(path):
        raise ValueError('请先选择导航PCD，再同步地面')
    points = np.column_stack(parse_pcd_xyz(path))
    hint = None
    hint_error = None
    if model is not None:
        try:
            hint = model.floor_hint(joints, body_z, tilt)
        except ValueError as exc:
            hint_error = str(exc)
    plane = estimate_ground(points, xy, 6.0, body_z=body_z, height_hint=hint)
    if hint_error:
        _runtime.push_log('info', f'点云地面拟合成功，未采用轮模型提示：{hint_error}')
    save_map_ground(path, vars(plane), xy)
    with STATE.lock:
        STATE.ground_model = (plane, xy)
    return plane, xy


async def _run_geometry_calibration_job(script: Path):
    """Return process diagnostics and parsed evidence on successful capture."""
    cp = await asyncio.to_thread(
        subprocess.run, [sys.executable, str(script)], cwd=str(_runtime.repo_root),
        capture_output=True, text=True, timeout=90, check=False)
    if cp.returncode:
        return cp, None
    path = _runtime.repo_root / "config" / "n01_latest_geometry.json"
    return cp, json.loads(path.read_text(encoding="utf-8"))
