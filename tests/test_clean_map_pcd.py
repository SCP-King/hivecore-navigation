"""Tests for offline PCD noise/dynamic-ghost cleaner."""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from clean_map_pcd import clean_pcd_file, clean_pcd_points


def _build_static_room() -> np.ndarray:
    xs = np.arange(0.0, 8.0, 0.1)
    ys = np.arange(0.0, 6.0, 0.1)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    floor = np.column_stack((gx.ravel(), gy.ravel(), np.full(gx.size, -0.9)))
    zs = np.arange(-0.9, 1.8, 0.1)
    wx, wz = np.meshgrid(xs, zs, indexing="ij")
    wall1 = np.column_stack((wx.ravel(), np.zeros(wx.size), wz.ravel()))
    wall2 = np.column_stack((wx.ravel(), np.full(wx.size, 6.0), wz.ravel()))
    return np.vstack([floor, wall1, wall2])


def test_cleaner_removes_dynamic_ghosts_flying_pixels_and_glass_reflections():
    static = _build_static_room()
    rng = np.random.default_rng(42)
    # 1. Sparse walking-person ghost trail in middle of room
    ghosts = np.column_stack((
        np.linspace(1.5, 6.5, 18),
        np.full(18, 3.0) + rng.normal(0.0, 0.08, 18),
        rng.uniform(0.1, 1.3, 18),
    ))
    # 2. Window-edge flying pixels scattered in air
    flying = np.column_stack((
        rng.uniform(1.0, 7.0, 30),
        rng.uniform(1.0, 5.0, 30),
        rng.uniform(0.2, 2.5, 30),
    ))
    # 3. Below-floor & above-ceiling glass double-bounce artifacts
    reflections = np.array([
        [3.0, 2.0, -3.5], [3.1, 2.0, -3.4], [3.2, 2.0, -3.6],
        [4.0, 3.0, 8.2], [4.1, 3.0, 8.3],
    ])
    noisy = np.vstack([static, ghosts, flying, reflections])
    cleaned, stats = clean_pcd_points(noisy, voxel_m=0.05)

    # Static floor & walls must be largely intact.
    assert len(cleaned) >= int(0.95 * len(static))
    # Glass mirror reflections below floor and above ceiling must be 100% gone.
    assert cleaned[:, 2].min() >= -1.2
    assert cleaned[:, 2].max() <= 3.0
    # Interior mid-air ghost/flying-pixel zone (y in [1.5, 4.5], z > -0.4) should be nearly empty.
    mid_air = (cleaned[:, 1] > 1.5) & (cleaned[:, 1] < 4.5) & (cleaned[:, 2] > -0.4)
    assert int(mid_air.sum()) <= 3, f"too many mid-air ghosts survived: {mid_air.sum()}"
    assert stats["output_points"] == len(cleaned)


def test_clean_pcd_file_roundtrip(tmp_path):
    import open3d as o3d

    static = _build_static_room()
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(static)
    src = tmp_path / "map.pcd"
    o3d.io.write_point_cloud(str(src), pcd)

    stats = clean_pcd_file(src)
    assert stats["output_points"] >= int(0.92 * len(static))
    reloaded = o3d.io.read_point_cloud(str(src))
    assert len(reloaded.points) == stats["output_points"]

    raw = tmp_path / "map.raw.pcd"
    original = raw.read_bytes()
    assert np.allclose(np.asarray(o3d.io.read_point_cloud(str(raw)).points), static)
    clean_pcd_file(src)
    assert raw.read_bytes() == original

    other = tmp_path / "other.pcd"
    other.write_bytes(original)
    clean_pcd_file(other, backup_raw=False)
    assert not (tmp_path / "other.raw.pcd").exists()
