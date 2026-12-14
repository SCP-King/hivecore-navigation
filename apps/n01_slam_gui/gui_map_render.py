# -*- coding: utf-8 -*-
"""2-D map rasterization, occupancy projection, and overlay rendering for N-01 SLAM GUI.

Decoupled from NiceGUI widgets: pure PIL / NumPy rendering functions that take
explicit view, pose, grid, and overlay parameters.
"""

from __future__ import annotations

import base64
import io
import json
import math
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image, ImageColor, ImageDraw

from gui_config import (
    GRID_IMAGE_PX,
    GRID_MAX_N,
    GRID_RES,
    GROUND_CLEARANCE_M,
    OCCUPANCY_GRID_DIR,
)
from map_presentation import occupancy_colors
from robot_projection import paint_robot

_BLANK_PNG = (
    "data:image/png;base64,"
    "iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII="
)

GRID_COLORS = {
    "unknown": (15, 18, 20),
    "free": (27, 33, 35),
    "occupied": (112, 166, 224),
    "dynamic": (225, 142, 64),
    "grid": (43, 48, 50),
    "trail": (150, 150, 140),
    "robot": (217, 89, 38),
    "goal": (30, 200, 140),
    "goal_failed": (225, 70, 70),
    "global_plan": (55, 125, 255),
    "global_plan_stale": (65, 85, 120),
    "plan": (35, 220, 220),
    "plan_stale": (225, 150, 60),
}

_GRID_UNKNOWN = (8, 12, 20)
_GRID_REACHABLE = (246, 246, 242)
_GRID_UNASSESSED = (76, 86, 105)
_GRID_FREE = (34, 58, 96)
_GRID_BASE = (82, 58, 128)
_GRID_REF = (178, 132, 255)
_GRID_LIVE = (79, 239, 219)
_GRID_BOTH = (255, 196, 87)
_GRID_CLEARED = (60, 110, 90)
_GRID_BASE_PTS: dict = {"pts": None, "base_grid": None, "base_boundary": None}
_OCC_BASE_CACHE: dict = {"key": None, "grid": None, "boundary": None, "path": None}


@dataclass(frozen=True)
class DisplaySnapshotKey:
    """Immutable contract for one process-shared 2-D display frame."""

    render_revision_key: tuple
    view_params: tuple


class ProcessRenderCache:
    """Small process-level cache; concurrent clients encode each frame once."""

    def __init__(self, max_entries: int = 8) -> None:
        self.max_entries = max(1, int(max_entries))
        self._lock = threading.Lock()
        self._entries: OrderedDict[DisplaySnapshotKey, object] = OrderedDict()

    def get_or_render(self, key: DisplaySnapshotKey, renderer):
        # Rendering while holding this lock deliberately coalesces simultaneous
        # misses from browser tabs. Rendering runs in a worker thread, never the
        # NiceGUI event loop.
        with self._lock:
            if key in self._entries:
                value = self._entries.pop(key)
                self._entries[key] = value
                return value
            value = renderer()
            self._entries[key] = value
            while len(self._entries) > self.max_entries:
                self._entries.popitem(last=False)
            return value

    def clear(self) -> None:
        with self._lock:
            self._entries.clear()


PROCESS_RENDER_CACHE = ProcessRenderCache()


def _points_to_grid_layer(points, res=0.1, max_cells=1_500_000):
    """Bin a point set into a coarse 2-D OccupancyGrid for low-cost rendering."""
    if points is None or not len(points):
        return None
    xy = points[:, :2]
    lo = xy.min(axis=0) - 0.1
    hi = xy.max(axis=0) + 0.1
    while True:
        w = max(1, int(math.ceil((hi[0] - lo[0]) / res)))
        h = max(1, int(math.ceil((hi[1] - lo[1]) / res)))
        if w * h <= max_cells:
            break
        res *= 1.5
    data = np.full((h, w), -1, np.int8)
    ix = np.floor((xy[:, 0] - lo[0]) / res).astype(np.int64)
    iy = np.floor((xy[:, 1] - lo[1]) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    data[iy[ok], ix[ok]] = 100
    return (data, float(lo[0]), float(lo[1]), float(res), time.monotonic())


def _placeholder_png(message):
    """Clean, grid-free dark radar standby canvas when map stream is not yet active."""
    try:
        img = Image.new("RGB", (GRID_IMAGE_PX, GRID_IMAGE_PX), (8, 12, 20))
        draw = ImageDraw.Draw(img)
        mid = GRID_IMAGE_PX // 2
        for radius in (GRID_IMAGE_PX // 7, GRID_IMAGE_PX // 4):
            draw.ellipse(
                (mid - radius, mid - radius, mid + radius, mid + radius),
                outline=(20, 30, 48),
                width=1,
            )
        draw.line([(mid - 14, mid), (mid + 14, mid)], fill=(30, 46, 72), width=1)
        draw.line([(mid, mid - 14), (mid, mid + 14)], fill=(30, 46, 72), width=1)
        buf = io.BytesIO()
        img.save(buf, format="PNG", compress_level=6)
        return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode()
    except Exception:  # noqa: BLE001
        return _BLANK_PNG


def _map_xy_to_pixel(x, y, view):
    px = int(round((x - view["x0"]) / view["size_m"] * GRID_IMAGE_PX))
    py = int(round((1.0 - (y - view["y0"]) / view["size_m"]) * GRID_IMAGE_PX))
    return px, py


def load_occupancy_base_for_pcd(pcd: str, grid_root: Path | None = None):
    """Load map_server PGM/JSON for display. Never used by localization math."""
    if not pcd:
        return None, None
    stem = Path(pcd).stem
    root = grid_root if grid_root is not None else OCCUPANCY_GRID_DIR
    nested_pgm = root / stem / f"{stem}.pgm"
    if nested_pgm.is_file():
        pgm = nested_pgm
        meta = root / stem / f"{stem}.json"
    else:
        pgm = root / f"{stem}.pgm"
        meta = root / f"{stem}.json"
    if not pgm.is_file():
        return None, None
    try:
        key = (
            str(pgm),
            int(pgm.stat().st_mtime_ns),
            str(meta),
            int(meta.stat().st_mtime_ns) if meta.is_file() else 0,
        )
    except OSError:
        return None, None
    if _OCC_BASE_CACHE.get("key") == key:
        return _OCC_BASE_CACHE["grid"], _OCC_BASE_CACHE["boundary"]
    try:
        data = np.asarray(Image.open(pgm).convert("L"), dtype=np.uint8)
        data = np.flipud(data)
        if meta.is_file():
            m = json.loads(meta.read_text(encoding="utf-8"))
            ox, oy, _ = m.get("origin", [0.0, 0.0, 0.0])[:3]
            res = float(m.get("resolution_m", 0.05))
            boundary = m.get("boundary_vertices_m") or []
        else:
            ox = oy = 0.0
            res = 0.05
            boundary = []
        grid = (data, float(ox), float(oy), float(res), boundary)
        _OCC_BASE_CACHE.update(key=key, grid=grid, boundary=boundary, path=str(pgm))
        return grid, boundary
    except (OSError, ValueError, KeyError, TypeError):
        return None, None


def rasterize_points(points, view, ground, dynamic_points, fitted=None, style=None):
    if points is None or len(points) == 0:
        return None, ground + GROUND_CLEARANCE_M, ground + 1.60
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
    base = ground if fitted is None else (
        fitted[0].height(x, y) + ground - fitted[0].height(*fitted[1])
    )
    zmin, zmax = ground + GROUND_CLEARANCE_M, ground + 1.60
    valid &= (z >= base + GROUND_CLEARANCE_M) & (z <= base + 1.60)
    if not valid.any():
        return None, zmin, zmax
    x, y = x[valid], y[valid]
    size_m = view["size_m"]
    n = max(60, min(GRID_MAX_N, int(round(size_m / GRID_RES))))
    res = size_m / n
    ix = np.floor((x - view["x0"]) / res).astype(np.int32)
    iy = np.floor((y - view["y0"]) / res).astype(np.int32)
    inside = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
    occ = np.zeros((n, n), dtype=np.uint8)
    occ[iy[inside], ix[inside]] = 1
    dyn = np.zeros_like(occ)
    if dynamic_points is not None and len(dynamic_points):
        dx, dy, dz = dynamic_points[:, 0], dynamic_points[:, 1], dynamic_points[:, 2]
        dbase = ground if fitted is None else (
            fitted[0].height(dx, dy) + ground - fitted[0].height(*fitted[1])
        )
        dmask = (
            np.isfinite(dx) & np.isfinite(dy) & np.isfinite(dz)
            & (dz >= dbase + 0.03) & (dz <= dbase + 1.60)
        )
        dix = np.floor((dx[dmask] - view["x0"]) / res).astype(np.int32)
        diy = np.floor((dy[dmask] - view["y0"]) / res).astype(np.int32)
        din = (dix >= 0) & (dix < n) & (diy >= 0) & (diy < n)
        dyn[diy[din], dix[din]] = 1
    if style is None:
        rgb = occupancy_colors(occ, dyn, res)
    else:
        ref_color, live_color, flat = style
        if flat:
            rgb = np.empty((n, n, 3), dtype=np.uint8)
            rgb[:] = _GRID_UNKNOWN
            rgb[occ.astype(bool)] = ref_color
            if dyn.any():
                rgb[dyn.astype(bool)] = live_color
        else:
            rgb = occupancy_colors(occ, dyn, res)
    return rgb, zmin, zmax


def draw_grid_overlay(img, view, pose, trail, goal_xy, plan_xy=None,
                      plan_active=True, goal_failed=False, global_xy=None,
                      global_active=True, trail_on=True, goal_yaw_rad=None,
                      missed_xy=None, lidar_range_m=15.0, blind_range_m=0.5):
    draw = ImageDraw.Draw(img)
    if missed_xy is not None and len(missed_xy):
        for mx, my in np.asarray(missed_xy, dtype=float)[:600, :2]:
            if not (math.isfinite(mx) and math.isfinite(my)):
                continue
            px, py = _map_xy_to_pixel(mx, my, view)
            if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
                draw.rectangle([px - 2, py - 2, px + 2, py + 2], fill=(249, 115, 22))
    if pose is not None and view.get("size_m", 0) > 0:
        rx, ry = float(pose[0]), float(pose[1])
        px_r, py_r = _map_xy_to_pixel(rx, ry, view)
        px_per_m = GRID_IMAGE_PX / float(view["size_m"])
        if lidar_range_m and lidar_range_m > 0:
            rr = max(2, int(round(float(lidar_range_m) * px_per_m)))
            draw.ellipse([px_r - rr, py_r - rr, px_r + rr, py_r + rr],
                         outline=(224, 64, 251), width=1)
        if blind_range_m and blind_range_m > 0:
            rb = max(2, int(round(float(blind_range_m) * px_per_m)))
            draw.ellipse([px_r - rb, py_r - rb, px_r + rb, py_r + rb],
                         outline=(251, 146, 60), width=1)
    if trail_on and trail:
        pts = [_map_xy_to_pixel(t[0], t[1], view) for t in trail]
        if len(pts) >= 2:
            draw.line(pts, fill=GRID_COLORS["trail"], width=2)
    if pose is not None:
        x, y, yaw = pose
        px, py = _map_xy_to_pixel(x, y, view)
        r = 7
        draw.polygon([
            (px + r * math.cos(yaw), py - r * math.sin(yaw)),
            (px + r * math.cos(yaw + 2.5), py - r * math.sin(yaw + 2.5)),
            (px + r * math.cos(yaw - 2.5), py - r * math.sin(yaw - 2.5)),
        ], fill=GRID_COLORS["robot"])
    if global_xy:
        global_px = [_map_xy_to_pixel(x, y, view) for x, y in global_xy]
        if len(global_px) >= 2:
            draw.line(
                global_px,
                fill=GRID_COLORS["global_plan" if global_active else "global_plan_stale"],
                width=2 if global_active else 1,
            )
    if plan_xy:
        plan_px = [_map_xy_to_pixel(x, y, view) for x, y in plan_xy]
        if len(plan_px) >= 2:
            draw.line(
                plan_px,
                fill=GRID_COLORS["plan" if plan_active else "plan_stale"],
                width=3 if plan_active else 2,
            )
    if goal_xy is not None:
        px, py = _map_xy_to_pixel(goal_xy[0], goal_xy[1], view)
        goal_color = GRID_COLORS["goal_failed" if goal_failed else "goal"]
        draw.ellipse([px - 7, py - 7, px + 7, py + 7], outline=goal_color, width=2)
        draw.line([(px - 10, py), (px + 10, py)], fill=goal_color, width=1)
        draw.line([(px, py - 10), (px, py + 10)], fill=goal_color, width=1)
        if goal_yaw_rad is not None:
            qx, qy = _map_xy_to_pixel(
                goal_xy[0] + math.cos(goal_yaw_rad),
                goal_xy[1] + math.sin(goal_yaw_rad),
                view,
            )
            draw.line([(px, py), (qx, qy)], fill=goal_color, width=2)
            for side in (-0.5, 0.5):
                hx = qx - 10 * math.cos(goal_yaw_rad + side)
                hy = qy + 10 * math.sin(goal_yaw_rad + side)
                draw.line([(qx, qy), (hx, hy)], fill=goal_color, width=2)
    return img


def _project_occupancy(ref, live, view, max_n, ref_color=None, live_color=None,
                       base=None, robot_xy=None, reach_layer=None,
                       search_layer=None, mapping=False, base_grid=None):
    """Project observed occupancy and the planner's latest search snapshot."""
    n = max(60, min(max_n, int(round(view["size_m"] / GRID_RES))))
    res = view["size_m"] / n
    x0, y0 = view["x0"], view["y0"]
    xs = x0 + (np.arange(n) + 0.5) * res
    ys = y0 + (np.arange(n) + 0.5) * res
    rgb = np.empty((n, n, 3), np.uint8)
    rgb[:] = _GRID_UNKNOWN
    ref_color = ref_color or _GRID_REF
    live_color = live_color or _GRID_LIVE
    if base is not None and len(base):
        bx = np.floor((base[:, 0] - x0) / res).astype(np.int64)
        by = np.floor((base[:, 1] - y0) / res).astype(np.int64)
        ok = (bx >= 0) & (bx < n) & (by >= 0) & (by < n)
        rgb[by[ok], bx[ok]] = _GRID_BASE

    def sample_layer(layer):
        if layer is None:
            return np.full((n, n), -1, dtype=np.int8)
        data, ox, oy, ores = layer[:4]
        h, w = data.shape
        ix = np.floor((xs - ox) / ores).astype(int)
        iy = np.floor((ys - oy) / ores).astype(int)
        valid = ((iy >= 0) & (iy < h))[:, None] & ((ix >= 0) & (ix < w))[None, :]
        sample = data[np.ix_(np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1))]
        return np.where(valid, sample, -1)

    if base_grid is not None:
        base_layer = sample_layer(base_grid)
        rgb[base_layer == 0] = ref_color
        rgb[base_layer >= 250] = _GRID_REACHABLE
        rgb[(base_layer > 0) & (base_layer < 250)] = _GRID_UNKNOWN

    background = sample_layer(reach_layer)
    static = sample_layer(ref)
    current = sample_layer(live)
    known = (background == 0) | (static == 0) | (current == 0)
    # Posterior / real-time map semantics: live free (current == 0) or session
    # posterior free (background == 0) immediately erases vanished static obstacles
    # from the prior display, while posterior obstacles (background == 100) keep
    # untouched prior walls + newly confirmed stationary obstacles.
    cleared_free = (current == 0) | (background == 0)
    if reach_layer is not None:
        obstacles = (background == 100) & (current != 0)
    else:
        obstacles = (static == 100) & (current != 0)
    search = sample_layer(search_layer)

    def search_coverage(layer):
        if layer is None:
            return np.zeros((n, n), dtype=bool)
        data, ox, oy, ores = layer[:4]
        h, w = data.shape
        ix = np.floor((xs - ox) / ores).astype(int)
        iy = np.floor((ys - oy) / ores).astype(int)
        return ((iy >= 0) & (iy < h))[:, None] & ((ix >= 0) & (ix < w))[None, :]

    covered = search_coverage(search_layer)
    if base_grid is not None:
        rgb[cleared_free] = _GRID_REACHABLE
    else:
        rgb[known] = _GRID_FREE
        if search_layer is None:
            rgb[known] = _GRID_UNASSESSED
        else:
            rgb[known & ~covered] = _GRID_UNASSESSED
            rgb[(current == 0) if mapping else (known & covered & (search == 0))] = _GRID_REACHABLE
    rgb[obstacles] = ref_color
    rgb[current == 100] = live_color
    return rgb


def _envelope_vertices(envelope):
    verts = envelope.get("vertices_m") or []
    centers = envelope.get("centers_x_m") or []
    radius = float(envelope.get("radius_m") or 0.0)
    if not verts and centers:
        verts = []
        for off in centers:
            for k in range(24):
                a = 2 * math.pi * k / 24
                verts.append([off + radius * math.cos(a), radius * math.sin(a)])
    return verts


def _goal_footprint_status(goal_xy, yaw, envelope, grids):
    """Return free/blocked/unknown for the goal footprint against reference/live grids."""
    if goal_xy is None or not envelope or not grids:
        return None
    verts = _envelope_vertices(envelope)
    if not verts:
        return None
    poly = np.asarray(verts, float)
    c, s2 = math.cos(yaw), math.sin(yaw)
    world = poly @ np.array([[c, s2], [-s2, c]]) + np.asarray(goal_xy, float)
    lo, hi = world.min(axis=0), world.max(axis=0)
    step = 0.05
    blocked = unknown = covered = False
    layers = [g for g in grids if g is not None]
    for x in np.arange(lo[0], hi[0] + step, step):
        for y in np.arange(lo[1], hi[1] + step, step):
            inside = False
            j = len(poly) - 1
            for i in range(len(world)):
                xi, yi = world[i]
                xj, yj = world[j]
                if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi:
                    inside = not inside
                j = i
            if not inside:
                continue
            covered = True
            any_valid = False
            for layer in layers:
                data, ox, oy, res = layer[0], layer[1], layer[2], layer[3]
                ix = int(math.floor((x - ox) / res))
                iy = int(math.floor((y - oy) / res))
                if 0 <= iy < data.shape[0] and 0 <= ix < data.shape[1]:
                    any_valid = True
                    val = int(data[iy, ix])
                    if val == 100:
                        blocked = True
                    elif val == -1:
                        unknown = True
            if not any_valid:
                unknown = True
    if not covered:
        return None
    if blocked:
        return "blocked"
    if unknown:
        return "unknown"
    return "free"


def _envelope_conflict_cells(pose, yaw, envelope, grids, global_grid=None, max_cells=800):
    """Return obstacle cells under the footprint, with layer names."""
    if pose is None or not envelope:
        return []
    verts = _envelope_vertices(envelope)
    if not verts:
        return []
    poly = np.asarray(verts, float)
    c, s = math.cos(yaw), math.sin(yaw)
    world = poly @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2], float)
    lo, hi = world.min(axis=0), world.max(axis=0)
    step = 0.05
    layers = [layer for layer in (grids or []) if layer is not None]
    if global_grid is not None:
        layers.append(global_grid)
    cells = []
    for x in np.arange(lo[0], hi[0] + step, step):
        for y in np.arange(lo[1], hi[1] + step, step):
            inside = False
            j = len(world) - 1
            for i in range(len(world)):
                xi, yi = world[i]
                xj, yj = world[j]
                if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi:
                    inside = not inside
                j = i
            if not inside:
                continue
            layer = None
            for k, item in enumerate(layers):
                data, ox, oy, res = item[0], item[1], item[2], item[3]
                ix = int(math.floor((x - ox) / res))
                iy = int(math.floor((y - oy) / res))
                if 0 <= iy < data.shape[0] and 0 <= ix < data.shape[1] and int(data[iy, ix]) == 100:
                    layer = "static" if k == 0 else "live" if k == 1 else "global"
                    break
            if layer:
                cells.append((float(x), float(y), layer, float(math.hypot(x - pose[0], y - pose[1]))))
    if not cells:
        for k, item in enumerate(layers):
            data, ox, oy, res = item[0], item[1], item[2], item[3]
            ix0 = int(math.floor((pose[0] - 0.8 - ox) / res))
            ix1 = int(math.floor((pose[0] + 0.8 - ox) / res))
            iy0 = int(math.floor((pose[1] - 0.8 - oy) / res))
            iy1 = int(math.floor((pose[1] + 0.8 - oy) / res))
            for iy in range(max(0, iy0), min(data.shape[0], iy1 + 1)):
                for ix in range(max(0, ix0), min(data.shape[1], ix1 + 1)):
                    if int(data[iy, ix]) != 100:
                        continue
                    x = ox + (ix + 0.5) * res
                    y = oy + (iy + 0.5) * res
                    d = float(math.hypot(x - pose[0], y - pose[1]))
                    if d <= 0.8:
                        cells.append((
                            float(x), float(y),
                            "static" if k == 0 else "live" if k == 1 else "global",
                            d,
                        ))
    cells.sort(key=lambda c: c[3])
    return cells[:max_cells]


def _paint_envelope_conflicts(img, view, cells):
    if not cells:
        return img
    draw = ImageDraw.Draw(img, "RGBA")
    colors = {"static": "#ff2d55", "live": "#ff00ff", "global": "#ff9f0a", "self": "#ffd60a"}
    for x, y, layer, _dist in cells:
        px, py = _map_xy_to_pixel(x, y, view)
        if not (0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX):
            continue
        rgb = ImageColor.getrgb(colors.get(layer, "#ff2d55"))
        r = 3
        draw.rectangle((px - r, py - r, px + r, py + r), fill=(*rgb, 190), outline=(*rgb, 255))
    return img


def _paint_goal_robot(img, view, goal_xy, yaw, polygons, color, alpha=95):
    """Semi-transparent URDF ghost at the goal, plus the 8 cm arrival tolerance."""
    if goal_xy is None or not polygons:
        return img
    overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    c, s = math.cos(yaw), math.sin(yaw)
    rgb = ImageColor.getrgb(color)
    for _link, poly in polygons:
        try:
            world = np.asarray(poly, float) @ np.array([[c, s], [-s, c]]) + np.asarray(goal_xy, float)
        except (TypeError, ValueError):
            continue
        pts = [_map_xy_to_pixel(x, y, view) for x, y in world]
        if len(pts) >= 3:
            draw.polygon(pts, fill=(*rgb, alpha), outline=(*rgb, 255))
    px, py = _map_xy_to_pixel(goal_xy[0], goal_xy[1], view)
    r = max(2, int(round(0.08 / view["size_m"] * GRID_IMAGE_PX)))
    draw.ellipse((px - r, py - r, px + r, py + r), outline=(*rgb, 220), width=1)
    return Image.alpha_composite(img.convert("RGBA"), overlay).convert("RGB")


def finish_frame(rgb, view, ground, pose, _pose_z, observed, inflated,
                 model_polygons, envelope, trail, goal_xy, plan_xy,
                 plan_active, goal_failed, global_xy, global_active,
                 trail_on, risk, blocked, zmin, zmax, goal_yaw=0.0, goal_fp=None,
                 envelope_conflict=None, base_boundary=None,
                 goal_yaw_overlay_rad=None):
    """Shared overlay/robot/PNG stage for point-cloud and occupancy-grid views."""
    img = Image.fromarray(rgb[::-1]).resize(
        (GRID_IMAGE_PX, GRID_IMAGE_PX), Image.Resampling.BILINEAR
    )
    if base_boundary:
        draw_b = ImageDraw.Draw(img)
        pts_b = [_map_xy_to_pixel(float(px), float(py), view) for px, py in base_boundary]
        if len(pts_b) >= 2:
            draw_b.line(pts_b + [pts_b[0]], fill=(255, 0, 0), width=2)
    if pose is not None:
        env = inflated[:, :2] if inflated is not None else None
        raw = None
        if observed is not None and _pose_z is not None:
            mask = (observed[:, 2] > ground + GROUND_CLEARANCE_M) & (observed[:, 2] <= ground + 1.60)
            raw = observed[mask, :2]
        if raw is not None and len(raw) and _GRID_BASE_PTS.get("mode") in ("导航栅格", "诊断"):
            step = max(1, len(raw) // 4000)
            draw_obs = ImageDraw.Draw(img)
            for ox, oy in raw[::step]:
                px, py = _map_xy_to_pixel(float(ox), float(oy), view)
                if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
                    draw_obs.rectangle([px - 1, py - 1, px + 1, py + 1], fill=(79, 239, 219))
        img = paint_robot(img, view, pose, model_polygons, envelope, env, observed=raw)
    if inflated is not None and len(inflated):
        base = img.convert("RGBA")
        layer = Image.new("RGBA", base.size, (0, 0, 0, 0))
        draw_inf = ImageDraw.Draw(layer)
        pts = inflated[:20000, :2]
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts):
            cell = 0.05
            keys = set(map(tuple, np.floor(pts / cell).astype(np.int64)))
            for x, y in keys:
                if not any(
                    (x + dx, y + dy) not in keys
                    for dx in (-1, 0, 1)
                    for dy in (-1, 0, 1)
                    if dx or dy
                ):
                    continue
                px, py = _map_xy_to_pixel((x + 0.5) * cell, (y + 0.5) * cell, view)
                if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
                    draw_inf.point((px, py), fill=(255, 150, 40, 220))
        img = Image.alpha_composite(base, layer).convert("RGB")
    img = draw_grid_overlay(
        img, view, pose, trail, goal_xy, plan_xy, plan_active,
        goal_failed, global_xy, global_active, trail_on,
        goal_yaw_rad=goal_yaw_overlay_rad,
    )
    if pose is not None and envelope:
        _verts = envelope.get("vertices_m") or []
        if _verts:
            _c, _s = math.cos(pose[2]), math.sin(pose[2])
            _world = np.asarray(_verts, float) @ np.array([[_c, _s], [-_s, _c]]) + np.asarray(pose[:2], float)
            _pts = [_map_xy_to_pixel(x, y, view) for x, y in _world]
            _draw = ImageDraw.Draw(img, "RGBA")
            _draw.polygon(_pts, fill=(79, 239, 219, 28), outline=(79, 239, 219, 220))
    if envelope_conflict:
        img = _paint_envelope_conflicts(img, view, envelope_conflict)
    if goal_xy is not None and model_polygons:
        color = {"free": "#4ade80", "blocked": "#ef4444", "unknown": "#94a3b8"}.get(
            goal_fp or "unknown", "#94a3b8"
        )
        img = _paint_goal_robot(img, view, goal_xy, goal_yaw, model_polygons, color)
    if goal_fp and goal_xy is not None and envelope:
        verts = _envelope_vertices(envelope)
        if verts:
            c, s2 = math.cos(goal_yaw), math.sin(goal_yaw)
            world = np.asarray(verts, float) @ np.array([[c, s2], [-s2, c]]) + np.asarray(goal_xy, float)
            pts = [_map_xy_to_pixel(x, y, view) for x, y in world]
            color = {"free": "#4ade80", "blocked": "#ef4444", "unknown": "#94a3b8"}[goal_fp]
            draw = ImageDraw.Draw(img, "RGBA")
            draw.polygon(pts, fill=(*ImageColor.getrgb(color), 55))
            draw.line(pts + [pts[0]], fill=color, width=2)
    window = _GRID_BASE_PTS.get("window")
    if window:
        x0, y0, x1, y1 = window
        p0 = _map_xy_to_pixel(x0, y0, view)
        p1 = _map_xy_to_pixel(x1, y1, view)
        draw = ImageDraw.Draw(img)
        draw.rectangle(
            (min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1])),
            outline="#64748b",
            width=2,
        )
    if risk is not None:
        draw = ImageDraw.Draw(img)
        for x, y in risk[:2000, :2]:
            px, py = _map_xy_to_pixel(x, y, view)
            if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
                draw.ellipse((px - 2, py - 2, px + 2, py + 2), outline="#f9df8d", width=1)
    if blocked is not None:
        px, py = _map_xy_to_pixel(blocked[0], blocked[1], view)
        if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
            draw = ImageDraw.Draw(img)
            color = blocked[2]
            draw.line((px - 7, py - 7, px + 7, py + 7), fill=color, width=3)
            draw.line((px - 7, py + 7, px + 7, py - 7), fill=color, width=3)
    buf = io.BytesIO()
    img.save(buf, format="PNG", compress_level=6)
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode(), zmin, zmax


def summarize_posterior_changes(posterior_grid, base_grid=None) -> dict:
    """Compute erased/added/total cell counts of the session posterior grid vs prior PGM."""
    if posterior_grid is None:
        return {"free_cells": 0, "occupied_cells": 0, "erased_cells": 0, "added_cells": 0}
    pdata, pox, poy, pres = posterior_grid[:4]
    free_cells = int((pdata == 0).sum())
    occ_cells = int((pdata == 100).sum())
    erased = 0
    added = 0
    if base_grid is not None:
        bdata, box, boy, bres = base_grid[:4]
        ph, pw = pdata.shape
        bh, bw = bdata.shape
        xs = pox + (np.arange(pw) + 0.5) * pres
        ys = poy + (np.arange(ph) + 0.5) * pres
        bx = np.floor((xs - box) / bres).astype(np.int64)
        by = np.floor((ys - boy) / bres).astype(np.int64)
        valid = ((by >= 0) & (by < bh))[:, None] & ((bx >= 0) & (bx < bw))[None, :]
        prior = np.where(valid, bdata[np.ix_(np.clip(by, 0, bh - 1), np.clip(bx, 0, bw - 1))], 205)
        erased = int(((prior == 0) & (pdata == 0)).sum())
        added = int(((prior != 0) & (pdata == 100)).sum())
    return {
        "free_cells": free_cells,
        "occupied_cells": occ_cells,
        "erased_cells": erased,
        "added_cells": added,
    }


def _write_binary_pcd_xyz(path: Path, xyz: np.ndarray) -> None:
    """Write an Nx3 float32 array as standard binary v0.7 PCD (compatible with SLAM3D Lite)."""
    pts = np.ascontiguousarray(xyz, dtype=np.float32).reshape(-1, 3)
    n = int(pts.shape[0])
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "wb") as f:
        f.write(header)
        f.write(pts.tobytes())


def save_posterior_map(
    posterior_grid,
    new_stem: str,
    *,
    source_pcd=None,
    base_grid=None,
    base_boundary=None,
    ground_plane=None,
    grid_out_dir: Path | None = None,
    maps_out_dir: Path | None = None,
    pcd_reader=None,
) -> dict:
    """Save the session-updated posterior map as a brand-new map (never overwriting prior).

    Writes map_server PGM + YAML + unified-palette PNG + JSON metadata, and when
    ``source_pcd`` is provided, also writes an updated binary PCD with erased static
    obstacles pruned and newly confirmed stationary obstacles added.
    """
    if posterior_grid is None:
        raise ValueError("posterior_grid is empty")
    stem = Path(str(new_stem or "").strip()).name
    if stem.lower().endswith((".pcd", ".pgm", ".png", ".yaml", ".json")):
        stem = Path(stem).stem
    stem = "".join(ch if (ch.isalnum() or ch in ("_", "-", ".")) else "_" for ch in stem).strip("._")
    if not stem:
        raise ValueError("invalid map name")

    pdata, pox, poy, pres = posterior_grid[:4]
    ph, pw = pdata.shape
    if ph <= 0 or pw <= 0 or not (pres > 1e-4):
        raise ValueError("invalid posterior_grid geometry")

    if base_grid is not None:
        bdata, box, boy, bres = base_grid[:4]
        bh, bw = bdata.shape
        res = float(bres)
        x0 = min(float(box), float(pox))
        y0 = min(float(boy), float(poy))
        x1 = max(float(box) + bw * res, float(pox) + pw * float(pres))
        y1 = max(float(boy) + bh * res, float(poy) + ph * float(pres))
        w = max(1, int(math.ceil((x1 - x0) / res)))
        h = max(1, int(math.ceil((y1 - y0) / res)))
        img = np.full((h, w), 205, dtype=np.uint8)
        ox_idx = int(round((float(box) - x0) / res))
        oy_idx = int(round((float(boy) - y0) / res))
        if 0 <= oy_idx and oy_idx + bh <= h and 0 <= ox_idx and ox_idx + bw <= w:
            img[oy_idx : oy_idx + bh, ox_idx : ox_idx + bw] = bdata
        else:
            xs_b = x0 + (np.arange(w) + 0.5) * res
            ys_b = y0 + (np.arange(h) + 0.5) * res
            ibx = np.floor((xs_b - float(box)) / res).astype(np.int64)
            iby = np.floor((ys_b - float(boy)) / res).astype(np.int64)
            ok_b = ((iby >= 0) & (iby < bh))[:, None] & ((ibx >= 0) & (ibx < bw))[None, :]
            img = np.where(ok_b, bdata[np.ix_(np.clip(iby, 0, bh - 1), np.clip(ibx, 0, bw - 1))], 205).astype(np.uint8)
        xs = x0 + (np.arange(w) + 0.5) * res
        ys = y0 + (np.arange(h) + 0.5) * res
        ipx = np.floor((xs - float(pox)) / float(pres)).astype(np.int64)
        ipy = np.floor((ys - float(poy)) / float(pres)).astype(np.int64)
        ok_p = ((ipy >= 0) & (ipy < ph))[:, None] & ((ipx >= 0) & (ipx < pw))[None, :]
        psamp = np.where(ok_p, pdata[np.ix_(np.clip(ipy, 0, ph - 1), np.clip(ipx, 0, pw - 1))], -1)
        erased_px = int(((img == 0) & (psamp == 0)).sum())
        added_px = int(((img != 0) & (psamp == 100)).sum())
        img[psamp == 0] = 254
        img[psamp == 100] = 0
    else:
        res = float(pres)
        x0, y0, w, h = float(pox), float(poy), int(pw), int(ph)
        img = np.full((h, w), 205, dtype=np.uint8)
        img[pdata == 0] = 254
        img[pdata == 100] = 0
        erased_px = 0
        added_px = int((pdata == 100).sum())

    out_root = Path(grid_out_dir) if grid_out_dir is not None else OCCUPANCY_GRID_DIR
    out_dir = out_root / stem
    out_dir.mkdir(parents=True, exist_ok=True)
    pgm_path = out_dir / f"{stem}.pgm"
    yaml_path = out_dir / f"{stem}.yaml"
    png_path = out_dir / f"{stem}.png"
    meta_path = out_dir / f"{stem}.json"

    Image.fromarray(np.flipud(img)).save(pgm_path)
    yaml_path.write_text(
        f"image: {pgm_path.name}\nresolution: {res:.6f}\n"
        f"origin: [{x0:.6f}, {y0:.6f}, 0.0]\nnegate: 0\n"
        f"occupied_thresh: 0.65\nfree_thresh: 0.196\n",
        encoding="utf-8",
    )

    rgb = np.empty((h, w, 3), dtype=np.uint8)
    rgb[:] = _GRID_UNKNOWN
    rgb[img >= 250] = _GRID_REACHABLE
    rgb[img == 0] = (190, 150, 255)
    pim = Image.fromarray(np.flipud(rgb))
    if base_boundary and len(base_boundary) >= 3:
        pd = ImageDraw.Draw(pim)
        hull_px = [((px - x0) / res, h - 1 - (py - y0) / res) for px, py in base_boundary]
        pd.line(hull_px + [hull_px[0]], fill=(255, 0, 0), width=2)
    pim.save(png_path)

    pcd_out_path = ""
    kept_points = 0
    src_pcd_path = Path(source_pcd) if source_pcd else None
    if src_pcd_path is not None and src_pcd_path.is_file() and maps_out_dir is not None and pcd_reader is not None:
        a, b, c = ground_plane if ground_plane is not None else (0.0, 0.0, -0.8688)
        xs_p, ys_p, zs_p = pcd_reader(str(src_pcd_path))
        g_z = a * xs_p + b * ys_p + c
        in_band = (zs_p > g_z + GROUND_CLEARANCE_M) & (zs_p <= g_z + 1.60)
        ix_p = np.floor((xs_p - float(pox)) / float(pres)).astype(np.int64)
        iy_p = np.floor((ys_p - float(poy)) / float(pres)).astype(np.int64)
        in_grid = (ix_p >= 0) & (ix_p < pw) & (iy_p >= 0) & (iy_p < ph)
        p_state = np.full(len(xs_p), -1, dtype=np.int8)
        p_state[in_grid] = pdata[iy_p[in_grid], ix_p[in_grid]]
        # Keep all ground/ceiling points + all obstacle-band points not erased by posterior free.
        keep_mask = (~in_band) | (p_state != 0)
        kept = np.column_stack((xs_p[keep_mask], ys_p[keep_mask], zs_p[keep_mask])).astype(np.float32)

        # Track which posterior cells already had obstacle-band points in the prior PCD.
        prior_occ = np.zeros((ph, pw), dtype=bool)
        band_in = in_band & in_grid
        prior_occ[iy_p[band_in], ix_p[band_in]] = True
        new_occ_y, new_occ_x = np.nonzero((pdata == 100) & (~prior_occ))
        if len(new_occ_x) > 0:
            nx = float(pox) + (new_occ_x.astype(np.float32) + 0.5) * float(pres)
            ny = float(poy) + (new_occ_y.astype(np.float32) + 0.5) * float(pres)
            ng = a * nx + b * ny + c
            added_layers = [
                np.column_stack((nx, ny, ng + z_off)).astype(np.float32)
                for z_off in (0.25, 0.55, 0.85)
            ]
            out_xyz = np.vstack([kept, *added_layers])
        else:
            out_xyz = kept
        kept_points = int(len(out_xyz))
        target_pcd = Path(maps_out_dir) / stem / f"{stem}.pcd"
        _write_binary_pcd_xyz(target_pcd, out_xyz)
        pcd_out_path = str(target_pcd)

    meta = {
        "schema": "n01.occupancy_grid.v1",
        "source_prior_pcd": str(src_pcd_path) if src_pcd_path else "",
        "pcd": pcd_out_path or (str(src_pcd_path) if src_pcd_path else ""),
        "pgm": str(pgm_path),
        "png": str(png_path),
        "yaml": str(yaml_path),
        "resolution_m": res,
        "origin": [x0, y0, 0.0],
        "size_px": [w, h],
        "ground_plane": list(ground_plane) if ground_plane is not None else [0.0, 0.0, -0.8688],
        "boundary_vertices_m": base_boundary or [],
        "posterior_update": {
            "erased_pixels": erased_px,
            "added_pixels": added_px,
            "kept_pcd_points": kept_points,
        },
    }
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return {
        "stem": stem,
        "pgm": str(pgm_path),
        "yaml": str(yaml_path),
        "png": str(png_path),
        "json": str(meta_path),
        "pcd": pcd_out_path,
        "erased_pixels": erased_px,
        "added_pixels": added_px,
        "kept_points": kept_points,
    }
