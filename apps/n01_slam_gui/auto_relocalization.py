"""Three-tier automatic relocalization for N-01 GUI (manual click remains fallback).

Tier 1: Last persisted reliable tracking pose for the active map + saved station poses.
Tier 2: Fast vectorized 2D Chamfer distance-field coarse-to-fine scan-to-map search
        with uniqueness check, feeding top candidates to vendor /initialpose 3D ICP.
Tier 3: Graceful fallback to manual map-click /initialpose when auto relocalization
        cannot reach high confidence.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import time
from typing import Iterable, Sequence

import numpy as np


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _canonical_map_key(map_path: str) -> str:
    text = str(map_path or "").strip()
    if not text:
        return ""
    try:
        return str(Path(text).expanduser().resolve())
    except OSError:
        return text


@dataclass(frozen=True)
class RelocCandidate:
    x: float
    y: float
    yaw: float
    source: str
    score: float = 0.0
    inlier_ratio: float = 0.0


@dataclass(frozen=True)
class GlobalSearchResult:
    candidates: tuple[RelocCandidate, ...] = ()
    best_inlier: float = 0.0
    second_distinct_inlier: float = 0.0
    margin: float = 0.0
    ambiguous: bool = False
    elapsed_ms: float = 0.0
    reason: str = ""


class LastPoseStore:
    """Atomic per-map last-known reliable tracking pose persistence."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)

    def _read_all(self) -> dict:
        if not self.path.is_file():
            return {}
        try:
            data = json.loads(self.path.read_text(encoding="utf-8"))
            return data if isinstance(data, dict) else {}
        except (OSError, ValueError):
            return {}

    def load(self, map_path: str) -> RelocCandidate | None:
        key = _canonical_map_key(map_path)
        if not key:
            return None
        entry = self._read_all().get(key)
        if not isinstance(entry, dict):
            return None
        try:
            x = float(entry["x"])
            y = float(entry["y"])
            yaw = float(entry["yaw"])
        except (KeyError, TypeError, ValueError):
            return None
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return None
        return RelocCandidate(x=x, y=y, yaw=wrap_angle(yaw), source="last_pose")

    def save(self, map_path: str, x: float, y: float, yaw: float) -> bool:
        key = _canonical_map_key(map_path)
        if not key or not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return False
        data = self._read_all()
        data[key] = {
            "x": round(float(x), 4),
            "y": round(float(y), 4),
            "yaw": round(wrap_angle(float(yaw)), 4),
            "updated_at": round(time.time(), 2),
        }
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix(self.path.suffix + ".tmp")
            tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(tmp, self.path)
            return True
        except OSError:
            return False


def collect_tier1_candidates(
    map_path: str,
    store: LastPoseStore | None = None,
    saved_stations: Iterable[dict] = (),
    min_sep_m: float = 0.25,
    min_sep_yaw_rad: float = 0.35,
    max_candidates: int = 5,
) -> list[RelocCandidate]:
    """Build deduplicated Tier-1 candidates: last known pose first, then saved stations."""
    out: list[RelocCandidate] = []

    def _add(cand: RelocCandidate) -> None:
        if len(out) >= max_candidates:
            return
        for prev in out:
            if (
                math.hypot(cand.x - prev.x, cand.y - prev.y) < min_sep_m
                and abs(wrap_angle(cand.yaw - prev.yaw)) < min_sep_yaw_rad
            ):
                return
        out.append(cand)

    if store is not None:
        last = store.load(map_path)
        if last is not None:
            _add(last)

    for st in saved_stations or ():
        if not isinstance(st, dict):
            continue
        try:
            x = float(st.get("x"))
            y = float(st.get("y"))
            yaw = float(st.get("yaw", 0.0) or 0.0)
        except (TypeError, ValueError):
            continue
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw):
            name = str(st.get("name") or "station")
            _add(RelocCandidate(x=x, y=y, yaw=wrap_angle(yaw), source=f"station:{name}"))

    return out


def compute_chamfer_distance_m(
    occupied_mask: np.ndarray,
    resolution: float,
    max_dist_m: float = 2.0,
) -> np.ndarray:
    """Fast pure-NumPy 2-pass Chamfer (3-4) distance transform in meters."""
    h, w = occupied_mask.shape
    dist = np.full((h, w), float(max_dist_m), dtype=np.float32)
    dist[occupied_mask] = 0.0
    step_o = float(resolution)
    step_d = float(resolution) * 1.41421356

    # Forward pass (row-vectorized in NumPy, O(H + W) Python ops)
    for y in range(h):
        row = dist[y]
        if y > 0:
            prev = dist[y - 1]
            np.minimum(row, prev + step_o, out=row)
            if w > 1:
                np.minimum(row[1:], prev[:-1] + step_d, out=row[1:])
                np.minimum(row[:-1], prev[1:] + step_d, out=row[:-1])
        for x in range(1, w):
            cand = row[x - 1] + step_o
            if cand < row[x]:
                row[x] = cand

    # Backward pass
    for y in range(h - 1, -1, -1):
        row = dist[y]
        if y + 1 < h:
            nxt = dist[y + 1]
            np.minimum(row, nxt + step_o, out=row)
            if w > 1:
                np.minimum(row[:-1], nxt[1:] + step_d, out=row[:-1])
                np.minimum(row[1:], nxt[:-1] + step_d, out=row[1:])
        for x in range(w - 2, -1, -1):
            cand = row[x + 1] + step_o
            if cand < row[x]:
                row[x] = cand

    return dist


def extract_wall_slice_2d(
    points_xyz: np.ndarray,
    z_min: float = 0.25,
    z_max: float = 1.60,
    min_range: float = 0.45,
    max_range: float = 12.0,
    max_points: int = 180,
) -> np.ndarray:
    """Extract a clean, uniformly downsampled 2D wall slice (Nx2) from a 3D lidar scan."""
    pts = np.asarray(points_xyz, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
        return np.zeros((0, 2), dtype=np.float32)
    finite = np.isfinite(pts[:, : min(3, pts.shape[1])]).all(axis=1)
    pts = pts[finite]
    if pts.shape[1] >= 3:
        pts = pts[(pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)]
    if len(pts) == 0:
        return np.zeros((0, 2), dtype=np.float32)
    xy = pts[:, :2]
    r2 = xy[:, 0] ** 2 + xy[:, 1] ** 2
    xy = xy[(r2 >= min_range * min_range) & (r2 <= max_range * max_range)]
    if len(xy) == 0:
        return np.zeros((0, 2), dtype=np.float32)
    # Deduplicate to 0.15 m voxels so walls have uniform weight regardless of range.
    q = np.floor(xy / 0.15).astype(np.int32)
    _, idx = np.unique(q, axis=0, return_index=True)
    xy = xy[np.sort(idx)]
    if len(xy) > max_points:
        step = np.linspace(0, len(xy) - 1, max_points).astype(np.int32)
        xy = xy[step]
    return xy.astype(np.float32, copy=False)


def normalize_occupancy_grid(grid: np.ndarray) -> np.ndarray:
    """Normalize either ROS OccupancyGrid (int8: -1/0/100) or PGM grayscale (uint8: 0=wall, 205=unk, 254=free)."""
    arr = np.asarray(grid)
    if arr.ndim != 2 or arr.size == 0:
        return np.zeros((0, 0), dtype=np.int8)
    if arr.dtype == np.uint8 and int(arr.max()) > 100:
        out = np.full(arr.shape, -1, dtype=np.int8)
        out[arr <= 80] = 100
        out[arr >= 230] = 0
        return out
    return arr.astype(np.int8, copy=False)


def global_scan_search_2d(
    grid: np.ndarray,
    origin_x: float,
    origin_y: float,
    resolution: float,
    scan_xy: np.ndarray,
    *,
    coarse_step_m: float = 0.50,
    coarse_yaw_bins: int = 24,
    inlier_thresh_m: float = 0.22,
    min_inlier_ratio: float = 0.48,
    min_uniqueness_margin: float = 0.05,
    top_k: int = 3,
) -> GlobalSearchResult:
    """Coarse-to-fine vectorized 2D global localization against an occupancy grid.

    Supports both ROS OccupancyGrid (-1/0/100) and PGM uint8 grayscale (0=wall, 254=free).
    """
    t0 = time.monotonic()
    arr = normalize_occupancy_grid(grid)
    pts = np.asarray(scan_xy, dtype=np.float32)
    if arr.ndim != 2 or arr.size == 0 or resolution <= 1e-6:
        return GlobalSearchResult(reason="empty_map_grid")
    if pts.ndim != 2 or pts.shape[0] < 16 or pts.shape[1] < 2:
        return GlobalSearchResult(reason="insufficient_scan_points")

    occ_mask = arr >= 65
    free_mask = arr == 0
    if not np.any(occ_mask):
        return GlobalSearchResult(reason="no_occupied_walls_in_map")
    if not np.any(free_mask):
        return GlobalSearchResult(reason="no_free_cells_in_map")

    h, w = arr.shape
    dist_map = compute_chamfer_distance_m(occ_mask, resolution, max_dist_m=1.5)

    # Sample candidate robot centers on free cells at coarse_step_m spacing.
    stride = max(1, int(round(coarse_step_m / resolution)))
    ys, xs = np.nonzero(free_mask[::stride, ::stride])
    if len(xs) == 0:
        ys, xs = np.nonzero(free_mask)
        stride = 1
    cand_x = origin_x + (xs * stride + 0.5) * resolution
    cand_y = origin_y + (ys * stride + 0.5) * resolution
    # Cap extreme maps cleanly while preserving full coverage.
    if len(cand_x) > 2400:
        pick = np.linspace(0, len(cand_x) - 1, 2400).astype(np.int32)
        cand_x = cand_x[pick]
        cand_y = cand_y[pick]

    yaws = np.linspace(-math.pi, math.pi, coarse_yaw_bins, endpoint=False, dtype=np.float32)
    inv_res = 1.0 / float(resolution)
    scan_x = pts[:, 0]
    scan_y = pts[:, 1]

    def _eval_batch(cx: np.ndarray, cy: np.ndarray, yaw_rad: float) -> tuple[np.ndarray, np.ndarray]:
        c = math.cos(yaw_rad)
        s = math.sin(yaw_rad)
        rx = scan_x * c - scan_y * s
        ry = scan_x * s + scan_y * c
        # Broadcast: (M, N)
        gx = np.floor((cx[:, None] + rx[None, :] - origin_x) * inv_res).astype(np.int32)
        gy = np.floor((cy[:, None] + ry[None, :] - origin_y) * inv_res).astype(np.int32)
        inside = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        gx_c = np.clip(gx, 0, w - 1)
        gy_c = np.clip(gy, 0, h - 1)
        d = np.where(inside, dist_map[gy_c, gx_c], 1.5)
        inlier = np.mean(d <= inlier_thresh_m, axis=1)
        mean_d = np.mean(np.minimum(d, 0.8), axis=1)
        score = inlier - 0.5 * mean_d
        return score, inlier

    # Coarse pass across all yaw bins
    coarse_peaks: list[tuple[float, float, float, float, float]] = []
    for yw in yaws:
        scores, inliers = _eval_batch(cand_x, cand_y, float(yw))
        if len(scores) == 0:
            continue
        k_local = min(4, len(scores))
        top_idx = np.argpartition(scores, -k_local)[-k_local:]
        for idx in top_idx:
            coarse_peaks.append(
                (float(scores[idx]), float(inliers[idx]), float(cand_x[idx]), float(cand_y[idx]), float(yw))
            )

    coarse_peaks.sort(key=lambda item: item[0], reverse=True)
    # Keep top 8 spatially/angularly separated coarse seeds for fine refinement.
    seeds: list[tuple[float, float, float]] = []
    for _, _, sx, sy, syaw in coarse_peaks:
        if any(
            math.hypot(sx - px, sy - py) < 0.70 and abs(wrap_angle(syaw - pyaw)) < 0.45
            for px, py, pyaw in seeds
        ):
            continue
        seeds.append((sx, sy, syaw))
        if len(seeds) >= 8:
            break

    # Fine refinement around each seed (+/- 0.36 m at 0.12 m, +/- 15 deg at 5 deg)
    d_offs = np.array([-0.36, -0.24, -0.12, 0.0, 0.12, 0.24, 0.36], dtype=np.float32)
    dx_g, dy_g = np.meshgrid(d_offs, d_offs)
    dx_flat = dx_g.ravel()
    dy_flat = dy_g.ravel()
    yaw_offs = np.radians([-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0])

    refined: list[RelocCandidate] = []
    for sx, sy, syaw in seeds:
        fx = sx + dx_flat
        fy = sy + dy_flat
        best_s = -1e9
        best_cand: RelocCandidate | None = None
        for dyw in yaw_offs:
            yw = wrap_angle(syaw + float(dyw))
            scores, inliers = _eval_batch(fx, fy, yw)
            j = int(np.argmax(scores))
            if float(scores[j]) > best_s:
                best_s = float(scores[j])
                best_cand = RelocCandidate(
                    x=float(fx[j]),
                    y=float(fy[j]),
                    yaw=yw,
                    source="global_2d_search",
                    score=float(scores[j]),
                    inlier_ratio=float(inliers[j]),
                )
        if best_cand is not None:
            refined.append(best_cand)

    refined.sort(key=lambda c: (c.score, c.inlier_ratio), reverse=True)
    # Deduplicate refined peaks into distinct hypotheses
    distinct: list[RelocCandidate] = []
    for c in refined:
        if any(
            math.hypot(c.x - prev.x, c.y - prev.y) < 0.80 and abs(wrap_angle(c.yaw - prev.yaw)) < 0.50
            for prev in distinct
        ):
            continue
        distinct.append(c)

    elapsed_ms = (time.monotonic() - t0) * 1000.0
    if not distinct:
        return GlobalSearchResult(elapsed_ms=elapsed_ms, reason="no_candidates_found")

    best = distinct[0]
    second_inlier = distinct[1].inlier_ratio if len(distinct) >= 2 else 0.0
    margin = best.inlier_ratio - second_inlier
    ambiguous = (len(distinct) >= 2) and (margin < min_uniqueness_margin) and (second_inlier >= min_inlier_ratio)

    if best.inlier_ratio < min_inlier_ratio:
        return GlobalSearchResult(
            candidates=tuple(distinct[:top_k]),
            best_inlier=best.inlier_ratio,
            second_distinct_inlier=second_inlier,
            margin=margin,
            ambiguous=ambiguous,
            elapsed_ms=elapsed_ms,
            reason="low_inlier_confidence",
        )

    return GlobalSearchResult(
        candidates=tuple(distinct[:top_k]),
        best_inlier=best.inlier_ratio,
        second_distinct_inlier=second_inlier,
        margin=margin,
        ambiguous=ambiguous,
        elapsed_ms=elapsed_ms,
        reason="ambiguous_symmetry" if ambiguous else "ok",
    )


def loc_converged(loc_status: dict, fitness_threshold: float) -> bool:
    """True when vendor localization reports reloc_ok=True with fitness <= threshold."""
    if not isinstance(loc_status, dict):
        return False
    if loc_status.get("reloc_ok") is not True:
        return False
    fit = loc_status.get("reloc_fitness")
    if fit is None:
        return False
    try:
        return math.isfinite(float(fit)) and float(fit) <= float(fitness_threshold)
    except (TypeError, ValueError):
        return False
