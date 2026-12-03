import math
from pathlib import Path
import sys

import numpy as np

GUI_DIR = Path(__file__).resolve().parents[1]
if str(GUI_DIR) not in sys.path:
    sys.path.insert(0, str(GUI_DIR))

from auto_relocalization import (  # noqa: E402
    LastPoseStore,
    collect_tier1_candidates,
    extract_wall_slice_2d,
    global_scan_search_2d,
    loc_converged,
    wrap_angle,
)


def _make_l_shaped_room(res: float = 0.1):
    """Asymmetric L-shaped room with an inner pillar: unique 2D scan signature."""
    w, h = 100, 80  # 10m x 8m
    grid = np.full((h, w), -1, dtype=np.int8)
    # Free interior: L-shape
    grid[10:70, 10:55] = 0
    grid[10:40, 55:90] = 0
    # Outer walls
    grid[10, 10:90] = 100
    grid[70, 10:56] = 100
    grid[40, 55:90] = 100
    grid[10:71, 10] = 100
    grid[40:71, 55] = 100
    grid[10:41, 90] = 100
    # Asymmetric inner shelf/pillar
    grid[24:31, 25:33] = 100
    return grid, -2.0, -1.5, res


def _raycast_synthetic_scan(grid, ox, oy, res, rx, ry, ryaw, n_rays=180):
    h, w = grid.shape
    pts = []
    for a in np.linspace(-math.pi, math.pi, n_rays, endpoint=False):
        wa = ryaw + a
        ca, sa = math.cos(wa), math.sin(wa)
        for r in np.arange(0.3, 10.0, 0.05):
            wx = rx + r * ca
            wy = ry + r * sa
            ix = int(math.floor((wx - ox) / res))
            iy = int(math.floor((wy - oy) / res))
            if ix < 0 or ix >= w or iy < 0 or iy >= h:
                break
            if grid[iy, ix] >= 65:
                pts.append((r * math.cos(a), r * math.sin(a), 0.8))
                break
    return np.asarray(pts, dtype=np.float32)


def test_last_pose_store_and_tier1_dedup(tmp_path):
    store = LastPoseStore(tmp_path / "last_pose.json")
    assert store.load("/maps/a.pcd") is None
    assert store.save("/maps/a.pcd", 1.25, -0.5, 1.57)
    assert store.save("/maps/b.pcd", -3.0, 2.0, -0.5)

    la = store.load("/maps/a.pcd")
    assert la is not None and abs(la.x - 1.25) < 1e-3 and abs(la.y + 0.5) < 1e-3
    assert la.source == "last_pose"

    stations = [
        {"name": "near_last", "x": 1.30, "y": -0.48, "yaw": 1.60},  # duplicate of last_pose
        {"name": "dock_a", "x": 4.0, "y": 1.0, "yaw": 0.0},
        {"name": "dock_b", "x": -1.0, "y": 2.0, "yaw": 3.14},
    ]
    cands = collect_tier1_candidates("/maps/a.pcd", store=store, saved_stations=stations)
    assert len(cands) == 3
    assert cands[0].source == "last_pose"
    assert cands[1].source == "station:dock_a"
    assert cands[2].source == "station:dock_b"


def test_global_scan_search_recovers_unknown_pose_in_asymmetric_room():
    grid, ox, oy, res = _make_l_shaped_room(res=0.1)
    true_x, true_y, true_yaw = 1.6, 1.2, math.radians(118.0)
    scan_xyz = _raycast_synthetic_scan(grid, ox, oy, res, true_x, true_y, true_yaw)
    scan_xy = extract_wall_slice_2d(scan_xyz)
    assert len(scan_xy) >= 40

    res_search = global_scan_search_2d(grid, ox, oy, res, scan_xy)
    assert res_search.reason == "ok", res_search
    assert not res_search.ambiguous
    assert len(res_search.candidates) >= 1
    best = res_search.candidates[0]
    err_xy = math.hypot(best.x - true_x, best.y - true_y)
    err_yaw_deg = abs(math.degrees(wrap_angle(best.yaw - true_yaw)))
    assert err_xy <= 0.25, f"xy error too large: {err_xy:.3f}m ({best})"
    assert err_yaw_deg <= 8.0, f"yaw error too large: {err_yaw_deg:.1f}deg ({best})"
    assert res_search.best_inlier >= 0.80

    # Also verify PGM uint8 grayscale format (0=occupied wall, 205=unknown, 254=free)
    pgm = np.full(grid.shape, 205, dtype=np.uint8)
    pgm[grid == 0] = 254
    pgm[grid >= 65] = 0
    res_pgm = global_scan_search_2d(pgm, ox, oy, res, scan_xy)
    assert res_pgm.reason == "ok", res_pgm
    assert not res_pgm.ambiguous
    best_pgm = res_pgm.candidates[0]
    assert math.hypot(best_pgm.x - true_x, best_pgm.y - true_y) <= 0.25
    assert abs(math.degrees(wrap_angle(best_pgm.yaw - true_yaw))) <= 8.0


def test_global_scan_search_flags_symmetric_square_ambiguity():
    # Perfectly symmetric 6m x 6m square room: 4-way rotational symmetry!
    grid = np.full((70, 70), -1, dtype=np.int8)
    grid[5:65, 5:65] = 0
    grid[5, 5:66] = 100
    grid[65, 5:66] = 100
    grid[5:66, 5] = 100
    grid[5:66, 65] = 100
    ox, oy, res = 0.0, 0.0, 0.1
    scan_xyz = _raycast_synthetic_scan(grid, ox, oy, res, 3.5, 3.5, 0.0)
    scan_xy = extract_wall_slice_2d(scan_xyz)
    res_search = global_scan_search_2d(grid, ox, oy, res, scan_xy)
    assert res_search.ambiguous is True
    assert res_search.reason == "ambiguous_symmetry"


def test_loc_converged_contract():
    assert loc_converged({"reloc_ok": True, "reloc_fitness": 0.024}, 0.08)
    assert not loc_converged({"reloc_ok": False, "reloc_fitness": 0.024}, 0.08)
    assert not loc_converged({"reloc_ok": True, "reloc_fitness": 0.15}, 0.08)
    assert not loc_converged({"reloc_ok": True, "reloc_fitness": None}, 0.08)
