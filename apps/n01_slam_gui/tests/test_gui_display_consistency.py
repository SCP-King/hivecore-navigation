"""Focused regressions for the GUI display snapshot/frame contracts."""
import ast
import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml


APP_DIR = Path(__file__).resolve().parents[1]
SOURCE = APP_DIR / "slam_lite_gui.py"
BRIDGE = APP_DIR / "ros_bridge.py"


def _top_functions(*names, source=SOURCE):
    tree = ast.parse(source.read_text(encoding="utf-8"))
    return [node for node in tree.body
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
            and node.name in names]


def test_non_map_prior_is_rejected_without_overwriting_state():
    tree = ast.parse(BRIDGE.read_text(encoding="utf-8"))
    method = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                  and node.name == "RosWorker")
    callback = next(node for node in method.body if isinstance(node, ast.FunctionDef)
                    and node.name == "_on_loc_map")
    old = np.asarray([[7.0, 8.0, 9.0]], dtype=np.float32)

    class State(SimpleNamespace):
        def recv(self, _key):
            raise AssertionError("rejected cloud must not count as received")

    state = State(lock=threading.Lock(), loc_pts=old, loc_seq=4,
                  loc_map_frame="map", loc_map_revision=3,
                  loc_map_rejected_count=0, loc_map_last_rejected_frame="")
    scope = dict(STATE=state, PointCloud2=object, push_log=lambda *_: None,
                 pc2_to_xyz=lambda _msg: (_ for _ in ()).throw(
                     AssertionError("rejected cloud must not be decoded")))
    scope["_runtime"] = SimpleNamespace(get_state=lambda: state, push_log=scope["push_log"], pc2_to_xyz=scope["pc2_to_xyz"])
    exec(compile(ast.Module(body=[callback], type_ignores=[]), str(BRIDGE), "exec"), scope)
    worker = SimpleNamespace(_allow_cloud_decode=lambda *_: True)
    msg = SimpleNamespace(header=SimpleNamespace(frame_id="n01_fast_lio_map"))
    scope["_on_loc_map"](worker, msg)
    assert state.loc_pts is old
    assert state.loc_seq == 4 and state.loc_map_revision == 3
    assert state.loc_map_rejected_count == 1


def test_reference_map_replaces_internal_registered_cloud_subscription():
    text = BRIDGE.read_text(encoding="utf-8")
    assert '"/n01/fast_lio/reference_map", PointCloud2, q_static' in text
    assert '"/n01/fast_lio/cloud_registered", PointCloud2, q_cloud' not in text


def test_scan_time_pose_wins_only_when_stamp_is_fresh():
    scope = {}
    exec(compile(ast.Module(body=_top_functions("_select_scan_synchronized_pose"),
                            type_ignores=[]), str(SOURCE), "exec"), scope)
    select = scope["_select_scan_synchronized_pose"]
    current = (4.0, 5.0, 0.4)
    scan = (3.0, 5.0, 0.2)
    chosen, skew = select(None, current, scan, 1_000_000_000, 1_180_000_000, True)
    assert chosen == scan and skew == 180.0
    chosen, skew = select(None, current, scan, 1_000_000_000, 1_300_000_000, True)
    assert chosen == current and skew == 300.0


def test_quick_align_uses_calibrated_pitch_and_forward_offset():
    scope = dict(np=np, math=math, yaml=yaml, Path=Path,
                 _runtime=SimpleNamespace(transform_path=APP_DIR.parents[1] / "config" / "n01_static_tf_params.yaml"))
    backend = APP_DIR / "mission_backend.py"
    exec(compile(ast.Module(body=_top_functions(
        "_rpy_matrix", "_load_lidar_to_base_extrinsic", "transform_lidar_points_to_base",
        source=backend),
        type_ignores=[]), str(backend), "exec"), scope)
    transformed = scope["transform_lidar_points_to_base"](
        np.asarray([[1.0, 0.0, 0.0]], dtype=np.float32))
    pitch = math.radians(10.326584)
    assert transformed[0, 0] == pytest.approx(math.cos(pitch) + 0.295, abs=1e-5)
    assert transformed[0, 2] == pytest.approx(-math.sin(pitch), abs=1e-5)


def test_process_render_cache_coalesces_identical_client_frames():
    sys.path.insert(0, str(APP_DIR))
    from gui_map_render import DisplaySnapshotKey, ProcessRenderCache

    cache = ProcessRenderCache()
    key = DisplaySnapshotKey((9, "map"), (0.0, 0.0, 20.0))
    calls = []

    def render():
        calls.append(1)
        time.sleep(0.03)
        return "one-png"

    values = []
    threads = [threading.Thread(target=lambda: values.append(cache.get_or_render(key, render)))
               for _ in range(2)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert values == ["one-png", "one-png"]
    assert len(calls) == 1


def test_compact_status_formats_locked_unaligned_and_stale_scan():
    scope = {"math": math}
    exec(compile(ast.Module(body=_top_functions("format_live_status_summary"),
                            type_ignores=[]), str(SOURCE), "exec"), scope)
    format_status = scope["format_live_status_summary"]
    locked = format_status(frame="map", localization_state="locked",
                           localization_quality_pct=98,
                           localization_error_m=0.035,
                           scan_pose_skew_ms=12, scan_active=True,
                           navigation_state="ready")
    assert "坐标系: map ✓" in locked
    assert "定位: 已锁定 (98% · 3.5cm)" in locked
    assert "扫描同步: 正常" in locked and "导航: 就绪" in locked
    stale = format_status(frame="n01_fast_lio_map", localization_state="relocalizing",
                          scan_pose_skew_ms=380, scan_active=True,
                          navigation_state="blocked")
    assert "坐标系: n01_fast_lio_map ⚠" in stale
    assert "定位: 重定位中" in stale
    assert "扫描同步: 延迟 380ms" in stale and "导航: 阻塞" in stale


def test_compact_status_never_formats_vendor_locked_drift_as_locked():
    scope = {"math": math}
    exec(compile(ast.Module(body=_top_functions("format_live_status_summary"),
                            type_ignores=[]), str(SOURCE), "exec"), scope)
    text = scope["format_live_status_summary"](
        frame="map", localization_state="locked", localization_health="DRIFT",
        scene_status={
            "prior_inlier_ratio": 0.10,
            "align_suggestion_ready": True,
            "align_correction_xyyaw": [1.329, 0.237, math.radians(10.0)],
        }, scan_active=True, scan_pose_skew_ms=20, navigation_state="blocked")
    assert "定位: 漂移 (重合率 10% · 建议修正 1.35m/10° · 建议重定位)" in text
    assert "定位: 已锁定" not in text



import pytest  # placed last so AST-only helpers above stay dependency-light


def test_prior_alignment_requires_recent_stationary_feedback():
    clock = SimpleNamespace(monotonic=lambda: 5., time_ns=lambda: 10_000_000_000)
    state = SimpleNamespace(age_of=lambda _: .1)
    feedback = dict(received_at=4.9, state="WAITING_FOR_FEEDBACK",
                    cmd_linear_x=0., cmd_angular_z=0.)
    scope = dict(time=clock, math=math, STATE=state, TASK_STATE=SimpleNamespace(feedback=feedback),
                 PROCS=SimpleNamespace(running=lambda _: True))
    exec(compile(ast.Module(body=_top_functions("_prior_alignment_can_apply"), type_ignores=[]),
                 str(SOURCE), "exec"), scope)
    can_apply = scope["_prior_alignment_can_apply"]
    scene = dict(prior_alignment_fresh=True)
    odom = dict(stamp_ns=9_900_000_000, frame="odom", child_frame="base_link",
                linear=[0., 0., 0.], angular=[0., 0., 0.])
    assert can_apply(scene, odom)
    assert not can_apply(dict(prior_alignment_fresh=False), odom)
    assert not can_apply(scene, dict(odom, linear=[.05, 0., 0.]))
    feedback["received_at"] = 4.
    assert not can_apply(scene, odom)
