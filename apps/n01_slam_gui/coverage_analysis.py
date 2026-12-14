"""Pure-NumPy coverage and missed-detection analysis for mapping and localization."""
from __future__ import annotations

import numpy as np


def _downsample_xy(points: np.ndarray, max_points: int) -> np.ndarray:
    if max_points <= 0 or len(points) == 0:
        return np.empty((0, 2), dtype=np.float32)
    pts = np.asarray(points, dtype=np.float32)
    if len(pts) <= max_points:
        return pts
    idx = np.linspace(0, len(pts), max_points, endpoint=False, dtype=np.intp)
    return pts[idx]


def _dilate_mask(mask: np.ndarray, radius: int) -> np.ndarray:
    """Fast pure-NumPy Chebyshev dilation with zero SciPy dependency."""
    out = np.asarray(mask, dtype=bool)
    for _ in range(max(0, int(radius))):
        padded = np.pad(out, 1, mode="constant", constant_values=False)
        h, w = out.shape
        acc = np.zeros_like(out)
        for dy in range(3):
            for dx in range(3):
                acc |= padded[dy:dy + h, dx:dx + w]
        out = acc
    return out


def _sample_grid_into(src_grid, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Sample (data, ox, oy, res) onto target 1D axis arrays xs, ys."""
    if src_grid is None:
        return np.full((len(ys), len(xs)), -1, dtype=np.int8)
    data, ox, oy, res = src_grid[:4]
    h, w = data.shape
    ix = np.floor((xs - float(ox)) / float(res)).astype(np.int64)
    iy = np.floor((ys - float(oy)) / float(res)).astype(np.int64)
    valid = ((iy >= 0) & (iy < h))[:, None] & ((ix >= 0) & (ix < w))[None, :]
    sampled = data[np.ix_(np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1))]
    return np.where(valid, sampled, -1)


def detect_mapping_blind_holes(
    obs_grid,
    floor_grid,
    pose,
    range_m: float = 15.0,
    blind_radius_m: float = 0.55,
    max_points: int = 500,
) -> np.ndarray:
    """Detect unscanned blind holes near the robot and inside the scanned footprint."""
    if pose is None or (obs_grid is None and floor_grid is None):
        return np.empty((0, 2), dtype=np.float32)
    rx, ry = float(pose[0]), float(pose[1])
    if not (np.isfinite(rx) and np.isfinite(ry)):
        return np.empty((0, 2), dtype=np.float32)
    res = 0.25
    radius = max(1.0, float(range_m))
    xs = np.arange(rx - radius, rx + radius + 1e-6, res, dtype=np.float64)
    ys = np.arange(ry - radius, ry + radius + 1e-6, res, dtype=np.float64)
    obs = _sample_grid_into(obs_grid, xs, ys) == 100
    floor = _sample_grid_into(floor_grid, xs, ys) == 0
    observed = obs | floor
    if not observed.any():
        return np.empty((0, 2), dtype=np.float32)

    dx = xs[None, :] - rx
    dy = ys[:, None] - ry
    dist2 = dx * dx + dy * dy
    in_range = (dist2 <= radius * radius) & (dist2 >= float(blind_radius_m) ** 2)
    # Only flag holes adjacent to already-scanned space (interior pockets or
    # near-field gaps within 6 m), never distant void outside building walls.
    near_scanned = _dilate_mask(observed, 3) & ~_dilate_mask(obs, 1)
    immediate_gap = dist2 <= min(radius, 6.0) ** 2
    holes = in_range & ~observed & (near_scanned | immediate_gap)
    iy, ix = np.nonzero(holes)
    if len(ix) == 0:
        return np.empty((0, 2), dtype=np.float32)
    pts = np.column_stack((xs[ix], ys[iy])).astype(np.float32)
    return _downsample_xy(pts, max_points)


def detect_localization_missed(
    ref_grid,
    live_grid,
    pose,
    range_m: float = 12.0,
    tol_cells: int = 2,
    max_points: int = 500,
) -> tuple[np.ndarray, np.ndarray]:
    """Compare prior static map vs live scan within range_m around pose.

    Returns `(missed_prior_xy, unmapped_live_xy)`:
      - missed_prior_xy: prior obstacles within range_m with no nearby live hit
      - unmapped_live_xy: live scan obstacles within range_m with no nearby prior hit
    """
    empty = np.empty((0, 2), dtype=np.float32)
    if pose is None or ref_grid is None or live_grid is None:
        return empty, empty
    rx, ry = float(pose[0]), float(pose[1])
    if not (np.isfinite(rx) and np.isfinite(ry)):
        return empty, empty
    res = 0.20
    radius = max(1.0, float(range_m))
    xs = np.arange(rx - radius, rx + radius + 1e-6, res, dtype=np.float64)
    ys = np.arange(ry - radius, ry + radius + 1e-6, res, dtype=np.float64)
    ref_occ = _sample_grid_into(ref_grid, xs, ys) == 100
    live_occ = _sample_grid_into(live_grid, xs, ys) == 100
    if not ref_occ.any() and not live_occ.any():
        return empty, empty

    dx = xs[None, :] - rx
    dy = ys[:, None] - ry
    in_range = (dx * dx + dy * dy) <= radius * radius

    live_near = _dilate_mask(live_occ, tol_cells)
    ref_near = _dilate_mask(ref_occ, tol_cells)

    my, mx = np.nonzero(in_range & ref_occ & ~live_near)
    uy, ux = np.nonzero(in_range & live_occ & ~ref_near)
    missed = np.column_stack((xs[mx], ys[my])).astype(np.float32) if len(mx) else empty
    unmapped = np.column_stack((xs[ux], ys[uy])).astype(np.float32) if len(ux) else empty
    return _downsample_xy(missed, max_points), _downsample_xy(unmapped, max_points)
