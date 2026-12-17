"""Process-owned localization coordination."""
import logging
import math
import os
import threading
import time


class RobotCoordinator:
    def __init__(self):
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self.auto_align_enabled = True
        self.initialpose_frame = 'map'
        self.fallback_map_path = ''
        self.synced_nav_pcd = ''
        self.synced_nav_ground_z: float | None = None
        self.synced_key: str | None = None
        self.last_align_seq = 0
        self.last_align_event: dict | None = None
        self.last_pose_saved_s = 0.0
        self.align_drift_since = 0.0
        self.align_last_sent = 0.0
        self.sync_busy = False
        self.sync_last_attempt = 0.0

    def start(self, step_fn):
        def run():
            while not self._stop.is_set():
                try:
                    step_fn()
                except Exception:
                    logging.exception("Robot coordination step failed")
                self._stop.wait(1.0)

        with self._lock:
            if self._thread and self._thread.is_alive():
                return
            self._stop.clear()
            self._thread = threading.Thread(target=run, name='n01-robot-coordinator', daemon=True)
            self._thread.start()

    def stop(self):
        with self._lock:
            self._stop.set()
            thread = self._thread
        if thread and thread is not threading.current_thread():
            thread.join()

    def set_auto_align(self, enabled):
        with self._lock:
            self.auto_align_enabled = enabled

    def set_initialpose_frame(self, frame):
        with self._lock:
            self.initialpose_frame = frame.strip() or 'map'

    def set_fallback_map_path(self, path):
        with self._lock:
            self.fallback_map_path = path.strip()

    def snapshot(self):
        with self._lock:
            return (self.synced_nav_pcd, self.synced_nav_ground_z,
                    self.last_align_seq, self.last_align_event)

    def persist_last_reliable_pose(self, state, session_mode, pose_store, fitness_threshold,
                                   loc_converged_fn, fallback_map_path='', now=None) -> bool:
        if session_mode != 'localization':
            return False
        now = time.monotonic() if now is None else now
        if now - self.last_pose_saved_s < 5.0:
            return False
        with state.lock:
            loc = dict(state.loc)
            scene = dict(getattr(state, 'scene_status', None) or {})
            pose = getattr(state, 'control_pose', None) or state.pose
        if (pose is None or str(loc.get('session')).lower() != 'tracking'
                or scene.get('posterior_write_frozen') is True
                or not loc_converged_fn(loc, fitness_threshold)):
            return False
        with self._lock:
            paths = (loc.get('map_path'), fallback_map_path, self.fallback_map_path)
        for path in paths:
            path = str(path or '').strip()
            if path.lower() not in ('', '—', '-', '(空)', 'none'):
                if pose_store.save(path, float(pose[0]), float(pose[1]), float(pose[2])):
                    self.last_pose_saved_s = now
                    return True
                break
        return False

    def maybe_auto_align_to_prior(self, state, session_mode, prior_align_can_apply_fn,
                                  request_initialpose_fn, push_log_fn, now=None) -> dict | None:
        with self._lock:
            enabled = self.auto_align_enabled
            frame = self.initialpose_frame
        if session_mode != 'localization' or not state.ros_ready or not enabled:
            self.align_drift_since = 0.0
            return None
        now = time.monotonic() if now is None else now
        if now - self.align_last_sent < 15.0:
            return
        with state.lock:
            _raw_sc = getattr(state, "scene_status", None)
            sc = dict(_raw_sc) if isinstance(_raw_sc, dict) else {}
            pose = state.pose
            odom = getattr(state, "odom_snapshot", None)
        if pose is None or not prior_align_can_apply_fn(sc, odom):
            self.align_drift_since = 0.0
            return
        corr = sc.get("align_correction_xyyaw")
        ready = bool(sc.get("align_suggestion_ready", False))
        raw_inl = float(sc.get("prior_inlier_ratio", 1.0) or 0.0)
        aln_inl = float(sc.get("aligned_inlier_ratio", raw_inl) or 0.0)
        if not (ready and isinstance(corr, (list, tuple)) and len(corr) >= 3):
            self.align_drift_since = 0.0
            return
        dx, dy, dyaw = float(corr[0]), float(corr[1]), float(corr[2])
        shift = math.hypot(dx, dy)
        high_conf_drift = (
            raw_inl < 0.45
            and aln_inl >= 0.65
            and (aln_inl - raw_inl) >= 0.20
            and shift <= 1.25 and abs(dyaw) <= 0.32
            and (shift >= 0.18 or abs(dyaw) >= 0.087)
        )
        if not high_conf_drift:
            self.align_drift_since = 0.0
            return
        if self.align_drift_since <= 0.0:
            self.align_drift_since = now
            return
        if now - self.align_drift_since < 2.5:
            return
        self.align_drift_since = 0.0
        self.align_last_sent = now
        nx = float(pose[0]) + dx
        ny = float(pose[1]) + dy
        nyaw = math.atan2(math.sin(float(pose[2]) + dyaw), math.cos(float(pose[2]) + dyaw))
        request_initialpose_fn(nx, ny, nyaw, frame)
        msg = (
            f"检测到静止漂移，已提交自动重定位初值：Δ=({dx:+.2f}m, {dy:+.2f}m, {math.degrees(dyaw):+.1f}°) · "
            f"重合率 {raw_inl * 100:.0f}%→{aln_inl * 100:.0f}%"
        )
        push_log_fn('ok', msg)
        event = dict(x=round(nx, 3), y=round(ny, 3),
                     yaw_deg=round(math.degrees(nyaw), 1), message=msg)
        with self._lock:
            self.last_align_event = event
            self.last_align_seq += 1
        return event

    def maybe_auto_sync_nav_context(self, state, session_mode, fit_ground_fn, push_log_fn,
                                    current_ground_z=None, now=None) -> None:
        if session_mode != 'localization':
            return
        with state.lock:
            loc = dict(state.loc)
            pose = state.pose
            model = getattr(state, 'ground_model', None)
        age = state.age_of('pose')
        path = str(loc.get('map_path') or '').strip()
        if (str(loc.get('session')).lower() != 'tracking'
                or loc.get('map_loaded') is not True or loc.get('reloc_ok') is not True
                or pose is None or age is None or age > 1.5 or not os.path.isfile(path)):
            return
        now = time.monotonic() if now is None else now
        with self._lock:
            changed = self.synced_nav_pcd != path
            if changed:
                self.synced_nav_pcd = path
                self.synced_nav_ground_z = self.synced_key = None
            z = self.synced_nav_ground_z if current_ground_z is None else current_ground_z
            mismatch = (model is not None and z is not None
                        and abs(z - model[0].height(*pose[:2])) > 0.05)
            launch = (not self.sync_busy and now - self.sync_last_attempt >= 5.0
                      and (self.synced_key != path or mismatch))
            if launch:
                self.sync_busy = True
                self.sync_last_attempt = now
        if changed:
            push_log_fn('info', f'定位进入跟踪，已自动同步导航 PCD：{path}')
        if not launch:
            return

        def fit():
            try:
                ground = fit_ground_fn(path, pose)
                with self._lock:
                    if ground is not None and self.synced_nav_pcd == path:
                        self.synced_nav_ground_z = ground
                        self.synced_key = path
            except Exception as exc:
                push_log_fn('warn', f'同步地面失败：{exc}')
            finally:
                with self._lock:
                    self.sync_busy = False

        threading.Thread(target=fit, name='n01-ground-fit', daemon=True).start()
