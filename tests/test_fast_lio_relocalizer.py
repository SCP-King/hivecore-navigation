"""Tests for Plan A gravity-aligned 4-DoF FAST-LIO2 global relocalizer."""
from __future__ import annotations

import math
from pathlib import Path
import ast
import sys

import numpy as np
import open3d as o3d
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "n01_fast_lio"))
from n01_fast_lio.global_relocalizer import GlobalRelocalizerEngine, _ang_diff, _pose_yaw, _yaw_mat4
from n01_fast_lio.relocalizer import (
    _blend_icp_correction,
    _icp_jump_metrics,
    _icp_tracking_jump_rejected,
    _interpolate_odom_sample,
    _pointcloud_xyz_numpy,
    _project_degenerate_translation,
)
from n01_fast_lio.wheel_aid import (
    WheelZuptGuard,
    compute_degenerate_wheel_correction,
)
from sensor_msgs.msg import PointCloud2, PointField


def _make_cloud(pts: np.ndarray) -> o3d.geometry.PointCloud:
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(pts.astype(float))
    return pcd


def _sample_wall(x0, y0, x1, y1, z0=-0.9, z1=1.6, step=0.2, slope_y=0.0):
    length = max(step, math.hypot(x1 - x0, y1 - y0))
    n_xy = int(round(length / step)) + 1
    n_z = int(round((z1 - z0) / step)) + 1
    ts = np.linspace(0.0, 1.0, n_xy)
    xs = x0 + (x1 - x0) * ts
    ys = y0 + (y1 - y0) * ts
    zs = np.linspace(z0, z1, n_z)
    gx, gz = np.meshgrid(xs, zs, indexing="ij")
    gy, _ = np.meshgrid(ys, zs, indexing="ij")
    gz = gz + slope_y * gy
    return np.column_stack((gx.ravel(), gy.ravel(), gz.ravel()))


def _sample_floor(xmin, xmax, ymin, ymax, z0=-0.9, step=0.25, slope_y=0.0):
    xs = np.arange(xmin, xmax + 1e-6, step)
    ys = np.arange(ymin, ymax + 1e-6, step)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    gz = z0 + slope_y * gy
    return np.column_stack((gx.ravel(), gy.ravel(), gz.ravel()))


def _sample_ceiling(xmin, xmax, ymin, ymax, z0=1.7, step=0.25, slope_y=0.0):
    return _sample_floor(xmin, xmax, ymin, ymax, z0=z0,
                         step=step, slope_y=slope_y)


def _build_l_corridor_map(slope_y: float = -0.02) -> np.ndarray:
    parts = [
        # Main room: x in [0, 8], y in [0, 8]
        _sample_floor(0.0, 8.0, 0.0, 8.0, slope_y=slope_y),
        _sample_wall(0.0, 0.0, 0.0, 8.0, slope_y=slope_y),
        _sample_wall(0.0, 8.0, 22.0, 8.0, slope_y=slope_y),
        _sample_wall(0.0, 0.0, 8.0, 0.0, slope_y=slope_y),
        _sample_wall(8.0, 0.0, 8.0, 5.0, slope_y=slope_y),
        # Corridor: x in [8, 22], y in [5, 8]
        _sample_floor(8.0, 22.0, 5.0, 8.0, slope_y=slope_y),
        _sample_wall(8.0, 5.0, 22.0, 5.0, slope_y=slope_y),
        _sample_wall(22.0, 5.0, 22.0, 8.0, slope_y=slope_y),
        # Interior pillar in the room for distinct geometry
        _sample_wall(3.0, 3.0, 4.0, 3.0, slope_y=slope_y),
        _sample_wall(4.0, 3.0, 4.0, 4.0, slope_y=slope_y),
    ]
    return np.vstack(parts)


def _extract_local_scan(map_pts: np.ndarray, true_pose: np.ndarray, radius_m: float = 9.0) -> np.ndarray:
    t_inv = np.linalg.inv(true_pose)
    local = map_pts @ t_inv[:3, :3].T + t_inv[:3, 3]
    dist = np.linalg.norm(local[:, :2], axis=1)
    return local[(dist >= 0.5) & (dist <= radius_m)]


def test_tier1_prior_auto_relocalizes_with_small_offset():
    map_pts = _build_l_corridor_map(slope_y=-0.02)
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    true_t = _yaw_mat4(5.0, 6.2, -0.02 * 6.2, math.radians(35.0))
    scan = _extract_local_scan(map_pts, true_t, radius_m=8.0)

    # Perturbed prior (+0.4 m, +8 deg) should lock cleanly in Tier 1.
    prior_t = _yaw_mat4(5.4, 6.0, 0.0, math.radians(43.0))
    res = engine.try_priors(scan, [("last_known_pose", prior_t)])
    assert res.status == "AUTO_PRIOR_OK", res.reason
    assert res.transform is not None
    err_xy = math.hypot(res.transform[0, 3] - true_t[0, 3], res.transform[1, 3] - true_t[1, 3])
    err_yaw = _ang_diff(_pose_yaw(res.transform), _pose_yaw(true_t))
    assert err_xy < 0.15
    assert err_yaw < math.radians(3.0)


def test_tier2_global_search_recovers_unknown_pose_on_sloped_map():
    map_pts = _build_l_corridor_map(slope_y=-0.02)
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    true_t = _yaw_mat4(6.5, 6.4, -0.02 * 6.4, math.radians(125.0))
    scan = _extract_local_scan(map_pts, true_t, radius_m=9.0)

    res = engine.search_global(scan)
    assert res.status == "AUTO_GLOBAL_OK", res.reason
    assert res.transform is not None
    err_xy = math.hypot(res.transform[0, 3] - true_t[0, 3], res.transform[1, 3] - true_t[1, 3])
    err_yaw = _ang_diff(_pose_yaw(res.transform), _pose_yaw(true_t))
    assert err_xy < 0.25
    assert err_yaw < math.radians(5.0)


def test_false_convergence_rejected_when_elevated_or_shifted():
    base = _build_l_corridor_map(slope_y=0.0)
    ceiling = _sample_ceiling(0.0, 22.0, 0.0, 8.0, z0=2.0)
    map_pts = np.vstack((base, ceiling))
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    true_t = _yaw_mat4(5.0, 6.2, -0.9, math.radians(35.0))
    scan = _extract_local_scan(map_pts, true_t, radius_m=8.0)

    elevated = true_t.copy()
    elevated[2, 3] += 0.85
    check = engine.verify_alignment(scan, elevated)
    assert not check.ok
    assert check.reason == "REJECTED_FLYING_Z"

    wrong = _yaw_mat4(15.0, 6.2, -0.05, math.radians(215.0))
    result = engine.try_priors(scan, [("deliberately_wrong", wrong)])
    assert result.status == "AUTO_REJECTED"
    assert result.reason in {
        "REJECTED_FLYING_Z", "REJECTED_WALL_MISMATCH",
        "REJECTED_TIGHT_FIT", "REJECTED_TIGHT_RMSE", "REJECTED_GHOST_WALLS",
    }


def test_strict_ghost_wall_gate_rejects_unexplained_walls_but_allows_clutter():
    map_pts = _build_l_corridor_map(slope_y=0.0)
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    pose = _yaw_mat4(5.0, 6.2, 0.0, math.radians(35.0))
    scan = _extract_local_scan(map_pts, pose, radius_m=8.0)
    scan_floor = float(np.percentile(scan[:, 2], 5))
    matched_struct = engine._source_cloud(
        engine.extract_structure_points(scan, scan_floor))
    matched_count = len(matched_struct.points)

    # These separated points form a wall far outside the map.  Construct the
    # additions from the voxelized structural count so the tested ratios are
    # stable across Open3D versions.
    def with_unexplained_wall(outlier_ratio: float) -> np.ndarray:
        count = math.ceil(matched_count * outlier_ratio / (1.0 - outlier_ratio))
        idx = np.arange(count, dtype=float)
        clutter = np.column_stack((
            40.0 + 0.25 * (idx % 20),
            40.0 + 0.25 * ((idx // 20) % 20),
            0.25 + 0.25 * (idx // 400),
        ))
        return np.vstack((scan, clutter))

    rejected = engine.verify_alignment(with_unexplained_wall(0.27), pose, strict=True)
    assert not rejected.ok
    assert rejected.reason == "REJECTED_GHOST_WALLS"
    assert rejected.struct_outlier_ratio > 0.25

    accepted = engine.verify_alignment(with_unexplained_wall(0.10), pose, strict=True)
    assert accepted.ok, accepted
    assert accepted.struct_outlier_ratio < 0.20


def test_real_robot_pitch_and_wall_quantization_pass_strict_verification(monkeypatch):
    map_pts = _build_l_corridor_map(slope_y=0.0)
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    pose = np.eye(4)
    pitch = math.radians(10.3)
    pose[:3, :3] = np.array([
        [math.cos(pitch), 0.0, math.sin(pitch)],
        [0.0, 1.0, 0.0],
        [-math.sin(pitch), 0.0, math.cos(pitch)],
    ])
    level_base_pose = np.eye(4)
    scan = _extract_local_scan(map_pts, np.eye(4), radius_m=8.0)

    class Evaluation:
        def __init__(self, fitness, rmse):
            self.fitness = fitness
            self.inlier_rmse = rmse

    def install_real_robot_metrics():
        results = iter((
            Evaluation(0.988, 0.076),
            Evaluation(0.930, 0.090),
            Evaluation(0.970, 0.100),
        ))
        monkeypatch.setattr(
            o3d.pipelines.registration, "evaluate_registration",
            lambda *args, **kwargs: next(results),
        )

    install_real_robot_metrics()
    alignment = engine.verify_alignment(scan, np.eye(4), strict=True)
    assert alignment.ok, alignment
    assert alignment.tight_rmse == pytest.approx(0.076)
    assert alignment.struct_rmse == pytest.approx(0.090)
    assert alignment.struct_fitness == pytest.approx(0.930)

    rotated_scan = scan @ pose[:3, :3].T
    pose[2, 3] = (engine.local_floor_z(pose[0, 3], pose[1, 3])
                  - float(np.percentile(rotated_scan[:, 2], 5)))
    pts_map = rotated_scan + pose[:3, 3]
    install_real_robot_metrics()
    imu_tilt_check = engine.verify_map_points(pts_map, pose, strict=True)
    assert not imu_tilt_check.ok
    assert imu_tilt_check.reason == "REJECTED_TILT"
    assert imu_tilt_check.tilt_deg == pytest.approx(10.3)

    install_real_robot_metrics()
    check = engine.verify_map_points(
        pts_map, pose, strict=True, tilt_pose=level_base_pose)
    assert check.ok, check
    assert check.reason != "REJECTED_TILT"
    assert check.tilt_deg == pytest.approx(0.0)


def test_global_search_with_floor_and_ceiling_ignores_ceiling_false_positives():
    base = _build_l_corridor_map(slope_y=0.0)
    # Dense horizontal surfaces deliberately outnumber the useful walls.
    floor = _sample_floor(0.0, 22.0, 0.0, 8.0, step=0.18)
    ceiling = _sample_ceiling(0.0, 22.0, 0.0, 8.0, z0=2.0, step=0.18)
    map_pts = np.vstack((base, floor, ceiling))
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    true_t = _yaw_mat4(6.5, 6.4, -0.9, math.radians(125.0))
    scan = _extract_local_scan(map_pts, true_t, radius_m=9.0)

    result = engine.search_global(scan)
    assert result.status == "AUTO_GLOBAL_OK", result.reason
    err_xy = np.linalg.norm(result.transform[:2, 3] - true_t[:2, 3])
    err_yaw = _ang_diff(_pose_yaw(result.transform), _pose_yaw(true_t))
    assert err_xy < 0.15
    assert err_yaw < math.radians(3.0)
    assert result.struct_fitness >= 0.50


def test_real_saved_map_global_relocalization_and_false_pose_rejection():
    path = Path("/home/demo/lyy/slam_data/maps/fast_lio_20261209_150012/fast_lio_20261209_150012.pcd")
    if not path.is_file():
        pytest.skip("recorded 2026-12-09 FAST-LIO map is not installed")
    cloud = o3d.io.read_point_cloud(str(path)).voxel_down_sample(0.2)
    pts = np.asarray(cloud.points)
    engine = GlobalRelocalizerEngine(cloud)
    # Select three reproducible cells that contain a real observable floor and
    # enough structure; edge cells can contain only wall/ceiling returns and do
    # not represent physically valid robot poses.
    choices = []
    stride = max(1, len(engine._candidates) // 24)
    for x, y, floor_z in engine._candidates[::stride]:
        candidate = _yaw_mat4(x, y, floor_z, math.radians(37 * len(choices)))
        candidate_scan = _extract_local_scan(pts, candidate, radius_m=8.0)
        if len(candidate_scan) < 50:
            continue
        if engine.verify_alignment(candidate_scan, candidate).ok:
            choices.append((x, y, floor_z))
        if len(choices) == 3:
            break
    assert len(choices) == 3, "real map did not provide three observable test poses"
    for index, (x, y, floor_z) in enumerate(choices):
        true_t = _yaw_mat4(x, y, floor_z, math.radians(37.0 * index))
        scan = _extract_local_scan(pts, true_t, radius_m=8.0)
        if len(engine.extract_structure_points(scan, np.percentile(scan[:, 2], 5))) < 25:
            continue
        result = engine.search_global(scan)
        if result.status == "AUTO_AMBIGUOUS":
            continue
        assert result.status == "AUTO_GLOBAL_OK", result.reason
        assert np.linalg.norm(result.transform[:2, 3] - true_t[:2, 3]) < 0.25
        assert _ang_diff(_pose_yaw(result.transform), _pose_yaw(true_t)) < math.radians(5)
    wrong = _yaw_mat4(choices[0][0] + 10.0, choices[0][1],
                      choices[0][2] + 0.85, 0.0)
    scan = _extract_local_scan(pts, _yaw_mat4(*choices[0], 0.0), radius_m=8.0)
    check = engine.verify_alignment(scan, wrong)
    assert not check.ok
    assert check.reason in {"REJECTED_FLYING_Z", "REJECTED_WALL_MISMATCH",
                            "REJECTED_TIGHT_FIT", "REJECTED_TIGHT_RMSE",
                            "REJECTED_GHOST_WALLS"}


def test_symmetric_corridor_triggers_ambiguity_guard():
    # Purely symmetric 30 m corridor with parallel walls + floor: no unique longitudinal cue.
    parts = [
        _sample_floor(0.0, 30.0, 0.0, 3.0),
        _sample_wall(0.0, 0.0, 30.0, 0.0),
        _sample_wall(0.0, 3.0, 30.0, 3.0),
    ]
    map_pts = np.vstack(parts)
    engine = GlobalRelocalizerEngine(_make_cloud(map_pts).voxel_down_sample(0.2))
    true_t = _yaw_mat4(15.0, 1.5, 0.0, 0.0)
    scan = _extract_local_scan(map_pts, true_t, radius_m=5.0)

    res = engine.search_global(scan)
    assert res.status == "AUTO_AMBIGUOUS", f"expected ambiguity rejection, got {res}"
    assert res.transform is None


def test_icp_tracking_jump_guard_metrics_reject_glitch_and_accept_small_drift():
    glitch = _yaw_mat4(0.61, 0.0, 0.0, math.radians(16.0))
    jump_m, jump_deg = _icp_jump_metrics(glitch)
    assert jump_m > 0.6
    assert jump_deg > 15.0
    assert _icp_tracking_jump_rejected(glitch, 0.6, 15.0)

    normal = _yaw_mat4(0.08, -0.03, 0.01, math.radians(2.0))
    drift_m, drift_deg = _icp_jump_metrics(normal)
    assert drift_m < 0.6
    assert drift_deg < 15.0
    assert not _icp_tracking_jump_rejected(normal, 0.6, 15.0)


def test_timestamp_matched_odom_lookup_interpolates_and_rejects_stale_cloud():
    samples = [
        (10.0, _yaw_mat4(0.0, 0.0, 0.0, 0.0), 0.1),
        (10.2, _yaw_mat4(2.0, 0.0, 0.0, math.radians(20.0)), 0.3),
    ]
    pose, yaw_rate, dt = _interpolate_odom_sample(samples, 10.1)
    assert pose[0, 3] == pytest.approx(1.0)
    assert _pose_yaw(pose) == pytest.approx(math.radians(10.0))
    assert yaw_rate == pytest.approx(0.2)
    assert dt == pytest.approx(0.1)
    assert _interpolate_odom_sample(samples, 10.36) is None


def test_tracking_icp_correction_is_smoothed_with_quarter_alpha():
    correction = _yaw_mat4(0.4, -0.2, 0.08, math.radians(12.0))
    blended = _blend_icp_correction(correction, 0.25)
    np.testing.assert_allclose(blended[:3, 3], [0.1, -0.05, 0.02], atol=1e-12)
    assert _pose_yaw(blended) == pytest.approx(math.radians(3.0))


def test_corridor_degeneracy_suppresses_longitudinal_but_keeps_lateral_correction():
    correction = _yaw_mat4(0.8, 0.2, 0.0, math.radians(4.0))
    # Parallel corridor walls have +/-Y normals: X is unobservable.
    normals = np.tile([0.0, 1.0, 0.0], (100, 1))
    projected, degenerate = _project_degenerate_translation(correction, normals)
    assert degenerate
    assert projected[0, 3] == pytest.approx(0.0, abs=1e-12)
    assert projected[1, 3] == pytest.approx(0.2)
    assert _pose_yaw(projected) == pytest.approx(math.radians(4.0))


def test_wheel_zupt_guard_sustained_enter_exit_hysteresis_and_stale_failsafe():
    guard = WheelZuptGuard()
    assert not guard.update(0.0, 0.0, 0.0, 10.0)
    assert not guard.update(0.019, 0.0, 0.029, 10.49)
    assert guard.update(0.0, 0.0, 0.0, 10.50)

    # Values between the enter and exit thresholds keep the stationary state.
    assert guard.update(0.03, 0.0, 0.04, 10.60)
    assert guard.update(0.041, 0.0, 0.0, 10.79)
    assert not guard.update(0.041, 0.0, 0.0, 10.99)

    guard.update(0.0, 0.0, 0.0, 20.0)
    assert guard.update(0.0, 0.0, 0.0, 20.5)
    assert guard.is_stationary(21.0)  # exactly 0.5 s remains fresh
    assert not guard.is_stationary(21.0001)


def test_corridor_wheel_aid_corrects_longitudinal_drift():
    delta, status = compute_degenerate_wheel_correction(
        1.0, (0.94, 0.0), 0.0, (1.0, 0.0), 0.05)
    assert status == "WHEEL_CORRIDOR_AID"
    assert delta == pytest.approx((0.015, 0.0))


def test_corridor_wheel_aid_rejects_sharp_turns_and_slip():
    turn_delta, turn_status = compute_degenerate_wheel_correction(
        1.0, (0.95, 0.0), 0.0, (1.0, 0.0), 0.301)
    assert turn_delta == (0.0, 0.0)
    assert turn_status == "INACTIVE"

    slip_delta, slip_status = compute_degenerate_wheel_correction(
        1.0, (0.70, 0.0), 0.0, (1.0, 0.0), 0.0)
    assert slip_delta == (0.0, 0.0)
    assert slip_status == "SLIP_REJECTED"


def test_wheel_odom_callbacks_never_read_odom_pose():
    root = Path(__file__).resolve().parents[1]
    package = root / "src" / "n01_fast_lio" / "n01_fast_lio"
    wheel_source = (package / "wheel_aid.py").read_text(encoding="utf-8")
    assert ".pose" not in wheel_source

    for filename in ("pose_adapter.py", "relocalizer.py"):
        source = (package / filename).read_text(encoding="utf-8")
        tree = ast.parse(source)
        callbacks = [
            node for node in ast.walk(tree)
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
            and node.name == "_on_wheel_odom"
        ]
        assert len(callbacks) == 1
        callback_source = ast.get_source_segment(source, callbacks[0])
        assert callback_source is not None
        assert ".pose" not in callback_source
        assert "msg.twist.twist" in callback_source


def test_vectorized_pointcloud_decoder_handles_offsets_row_padding_and_nans():
    import struct

    msg = PointCloud2()
    msg.width, msg.height = 2, 2
    msg.point_step, msg.row_step = 20, 44
    msg.fields = [
        PointField(name="z", offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name="x", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    values = [(1, 2, 3), (4, 5, 6), (7, 8, 9), (float("nan"), 11, 12)]
    data = bytearray(msg.row_step * msg.height)
    for index, xyz in enumerate(values):
        row, col = divmod(index, msg.width)
        struct.pack_into("<fff", data, row * msg.row_step + col * msg.point_step + 4, *xyz)
    msg.data = bytes(data)
    np.testing.assert_allclose(
        _pointcloud_xyz_numpy(msg),
        np.asarray(values[:3], dtype=np.float64),
    )
