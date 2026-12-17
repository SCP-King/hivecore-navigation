"""Map geometry and PNG rendering from explicit frame inputs."""
import base64
import io
import math
import time

import numpy as np
from PIL import Image, ImageColor, ImageDraw

from gui_config import GRID_IMAGE_PX, GRID_MAX_N, GRID_RES, GROUND_CLEARANCE_M
from gui_map_render import (
    GRID_COLORS, _GRID_BASE, _GRID_FREE, _GRID_LIVE, _GRID_REACHABLE,
    _GRID_REF, _GRID_UNASSESSED, _GRID_UNKNOWN, _map_xy_to_pixel,
    _paint_envelope_conflicts, _paint_goal_robot, rasterize_points,
)
from robot_projection import paint_robot


def _points_to_grid_layer(points, res=.1, max_cells=1_500_000):
    """Bin a point set into a coarse 2-D OccupancyGrid for low-cost rendering."""
    if points is None or not len(points):
        return None
    xy = points[:, :2]
    lo = xy.min(axis=0) - .1
    hi = xy.max(axis=0) + .1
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


def _mapping_static_points(points, ground):
    """Filter mapping cloud with the same height band used by the nav static layer."""
    if points is None or not len(points):
        return None
    z = points[:, 2]
    return points[(z > ground + GROUND_CLEARANCE_M) & (z <= ground + 1.60)]


def _rasterize(points, view, ground, dynamic_points, style=None, fitted=None):
    return rasterize_points(points, view, ground, dynamic_points, fitted=fitted, style=style)


def _grid_overlay(img, view, pose, trail, goal_xy, plan_xy=None,
                  plan_active=True, goal_failed=False, global_xy=None,
                  global_active=True, trail_on=True,
                  missed_on=False, lidar_ring_on=False, missed_xy=None, gyaw=None):
    draw = ImageDraw.Draw(img)
    if not missed_on:
        missed_xy = None
    if missed_xy is not None and len(missed_xy):
        for mx, my in np.asarray(missed_xy, dtype=float)[:600, :2]:
            if not (math.isfinite(mx) and math.isfinite(my)):
                continue
            px_m, py_m = _map_xy_to_pixel(mx, my, view)
            if 0 <= px_m < GRID_IMAGE_PX and 0 <= py_m < GRID_IMAGE_PX:
                draw.rectangle([px_m - 2, py_m - 2, px_m + 2, py_m + 2], fill=(249, 115, 22))
    if lidar_ring_on and pose is not None and view.get('size_m', 0) > 0:
        px_r, py_r = _map_xy_to_pixel(float(pose[0]), float(pose[1]), view)
        px_per_m = GRID_IMAGE_PX / float(view['size_m'])
        rr = max(2, int(round(15.0 * px_per_m)))
        draw.ellipse([px_r - rr, py_r - rr, px_r + rr, py_r + rr], outline=(224, 64, 251), width=1)
        rb = max(2, int(round(0.5 * px_per_m)))
        draw.ellipse([px_r - rb, py_r - rb, px_r + rb, py_r + rb], outline=(251, 146, 60), width=1)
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
            draw.line(global_px,
                      fill=GRID_COLORS["global_plan" if global_active
                                       else "global_plan_stale"],
                      width=2 if global_active else 1)
    if plan_xy:
        plan_px = [_map_xy_to_pixel(x, y, view) for x, y in plan_xy]
        if len(plan_px) >= 2:
            draw.line(plan_px,
                      fill=GRID_COLORS["plan" if plan_active else "plan_stale"],
                      width=3 if plan_active else 2)
    if goal_xy is not None:
        px, py = _map_xy_to_pixel(goal_xy[0], goal_xy[1], view)
        goal_color = GRID_COLORS["goal_failed" if goal_failed else "goal"]
        draw.ellipse([px - 7, py - 7, px + 7, py + 7],
                     outline=goal_color, width=2)
        draw.line([(px - 10, py), (px + 10, py)], fill=goal_color, width=1)
        draw.line([(px, py - 10), (px, py + 10)], fill=goal_color, width=1)
        if gyaw is not None:
            qx, qy = _map_xy_to_pixel(goal_xy[0] + math.cos(gyaw), goal_xy[1] + math.sin(gyaw), view)
            draw.line([(px, py), (qx, qy)], fill=goal_color, width=2)
            for side in (-0.5, 0.5):
                hx = qx - 10 * math.cos(gyaw + side)
                hy = qy + 10 * math.sin(gyaw + side)
                draw.line([(qx, qy), (hx, hy)], fill=goal_color, width=2)
    return img


def _render_grid_frame(points, view, ground, dynamic_points, pose, _pose_z,
                       observed, inflated, model_polygons, envelope, trail,
                       goal_xy, plan_xy, plan_active, goal_failed, global_xy,
                       global_active, trail_on, risk=None, blocked=None, style=None,
                       missed_on=False, lidar_ring_on=False, *, layers=None, arrow_yaw=None, fitted=None):
    """Render a point-cloud frame from the supplied snapshot."""
    rgb, zmin, zmax = _rasterize(points, view, ground, dynamic_points, style, fitted)
    if rgb is None:
        return None, zmin, zmax
    return _finish_frame(rgb, view, ground, pose, _pose_z, observed, inflated,
                         model_polygons, envelope, trail, goal_xy, plan_xy,
                         plan_active, goal_failed, global_xy, global_active,
                         trail_on, risk, blocked, zmin, zmax,
                         missed_on=missed_on, lidar_ring_on=lidar_ring_on,
                         layers=layers, arrow_yaw=arrow_yaw)


def _finish_frame(rgb, view, ground, pose, _pose_z, observed, inflated,
                  model_polygons, envelope, trail, goal_xy, plan_xy,
                  plan_active, goal_failed, global_xy, global_active,
                  trail_on, risk, blocked, zmin, zmax, goal_yaw=0.0, goal_fp=None,
                  envelope_conflict=None, base_boundary=None,
                  missed_on=False, lidar_ring_on=False, *, layers=None, arrow_yaw=None):
    """Shared overlay/robot/PNG stage for point-cloud and occupancy-grid views."""
    layers = layers or {}
    img = Image.fromarray(rgb[::-1]).resize(
        (GRID_IMAGE_PX, GRID_IMAGE_PX), Image.Resampling.BILINEAR)
    if base_boundary:
        draw_b = ImageDraw.Draw(img)
        pts_b = [_map_xy_to_pixel(float(px), float(py), view) for px, py in base_boundary]
        if len(pts_b) >= 2:
            draw_b.line(pts_b + [pts_b[0]], fill=(255, 0, 0), width=2)
    if pose is not None:
        env = inflated[:, :2] if inflated is not None else None
        raw = None
        if observed is not None and _pose_z is not None:
            mask = ((observed[:, 2] > ground + GROUND_CLEARANCE_M)
                    & (observed[:, 2] <= ground + 1.60))
            raw = observed[mask, :2]
        if raw is not None and len(raw) and layers.get('mode') in ('导航栅格', '诊断'):
            # Include live obstacles seen by the planner and controller.
            step = max(1, len(raw) // 4000)
            draw_obs = ImageDraw.Draw(img)
            for ox, oy in raw[::step]:
                px, py = _map_xy_to_pixel(float(ox), float(oy), view)
                if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
                    draw_obs.rectangle([px - 1, py - 1, px + 1, py + 1], fill=(79, 239, 219))
        img = paint_robot(img, view, pose, model_polygons, envelope, env, observed=raw)
    # Inflation is a separate planning layer: show it as translucent orange
    # instead of hiding it inside the robot envelope.
    if inflated is not None and len(inflated):
        # Draw only the inflation frontier. Filling every inflation voxel
        # hides the static/live layers and makes the whole map look brown.
        base = img.convert("RGBA")
        layer = Image.new("RGBA", base.size, (0, 0, 0, 0))
        draw_inf = ImageDraw.Draw(layer)
        pts = inflated[:20000, :2]
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts):
            cell = .05
            keys = set(map(tuple, np.floor(pts / cell).astype(np.int64)))
            for x, y in keys:
                if not any((x + dx, y + dy) not in keys
                           for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                           if dx or dy):
                    continue
                px, py = _map_xy_to_pixel((x + .5) * cell, (y + .5) * cell, view)
                if 0 <= px < GRID_IMAGE_PX and 0 <= py < GRID_IMAGE_PX:
                    draw_inf.point((px, py), fill=(255, 150, 40, 220))
        img = Image.alpha_composite(base, layer).convert("RGB")
    overlay_kw = {'missed_on': missed_on, 'lidar_ring_on': lidar_ring_on} if (missed_on or lidar_ring_on) else {}
    if missed_on:
        overlay_kw["missed_xy"] = layers.get("missed_xy")
    if arrow_yaw is not None:
        overlay_kw["gyaw"] = arrow_yaw
    img = _grid_overlay(img, view, pose, trail, goal_xy, plan_xy, plan_active,
                        goal_failed, global_xy, global_active, trail_on, **overlay_kw)
    if pose is not None and envelope:
        _verts = envelope.get('vertices_m') or []
        if _verts:
            _c, _s = math.cos(pose[2]), math.sin(pose[2])
            _world = np.asarray(_verts, float) @ np.array([[_c, _s], [-_s, _c]]) + np.asarray(pose[:2], float)
            _pts = [_map_xy_to_pixel(x, y, view) for x, y in _world]
            _draw = ImageDraw.Draw(img, 'RGBA')
            _draw.polygon(_pts, fill=(79, 239, 219, 28), outline=(79, 239, 219, 220))
    if envelope_conflict:
        img = _paint_envelope_conflicts(img, view, envelope_conflict)
    if goal_xy is not None and model_polygons:
        color = {'free': '#4ade80', 'blocked': '#ef4444',
                 'unknown': '#94a3b8'}.get(goal_fp or 'unknown', '#94a3b8')
        img = _paint_goal_robot(img, view, goal_xy, goal_yaw, model_polygons, color)
    if goal_fp and goal_xy is not None and envelope:
        verts = envelope.get('vertices_m') or []
        centers = envelope.get('centers_x_m') or []
        radius = float(envelope.get('radius_m') or 0.0)
        if not verts and centers:
            verts = []
            for off in centers:
                for k in range(24):
                    a = 2*math.pi*k/24
                    verts.append([off + radius*math.cos(a), radius*math.sin(a)])
        if verts:
            c, s2 = math.cos(goal_yaw), math.sin(goal_yaw)
            world = np.asarray(verts, float) @ np.array([[c, s2], [-s2, c]]) + np.asarray(goal_xy, float)
            pts = [_map_xy_to_pixel(x, y, view) for x, y in world]
            color = {'free': '#4ade80', 'blocked': '#ef4444', 'unknown': '#94a3b8'}[goal_fp]
            draw = ImageDraw.Draw(img, 'RGBA')
            draw.polygon(pts, fill=(*ImageColor.getrgb(color), 55))
            draw.line(pts + [pts[0]], fill=color, width=2)
    window = layers.get('window')
    if window:
        x0, y0, x1, y1 = window
        p0 = _map_xy_to_pixel(x0, y0, view)
        p1 = _map_xy_to_pixel(x1, y1, view)
        draw = ImageDraw.Draw(img)
        draw.rectangle((min(p0[0], p1[0]), min(p0[1], p1[1]),
                        max(p0[0], p1[0]), max(p0[1], p1[1])),
                       outline='#64748b', width=2)
    if risk is not None:
        draw=ImageDraw.Draw(img)
        for x,y in risk[:2000,:2]:
            px,py=_map_xy_to_pixel(x,y,view)
            if 0<=px<GRID_IMAGE_PX and 0<=py<GRID_IMAGE_PX:draw.ellipse((px-2,py-2,px+2,py+2),outline='#f9df8d',width=1)
    if blocked is not None:
        px,py=_map_xy_to_pixel(blocked[0],blocked[1],view)
        if 0<=px<GRID_IMAGE_PX and 0<=py<GRID_IMAGE_PX:
            draw=ImageDraw.Draw(img);color=blocked[2]
            draw.line((px-7,py-7,px+7,py+7),fill=color,width=3)
            draw.line((px-7,py+7,px+7,py-7),fill=color,width=3)
    buf = io.BytesIO()
    img.save(buf, format="PNG", compress_level=1)
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode(), zmin, zmax


def _project_occupancy(ref, live, view, max_n, ref_color=None, live_color=None, base=None, robot_xy=None, reach_layer=None, search_layer=None, mapping=False, base_grid=None):
    """Project observed occupancy and the planner’s latest search snapshot."""
    n = max(60, min(max_n, int(round(view['size_m'] / GRID_RES))))
    res = view['size_m'] / n
    x0, y0 = view['x0'], view['y0']
    xs = x0 + (np.arange(n) + .5) * res
    ys = y0 + (np.arange(n) + .5) * res
    rgb = np.empty((n, n, 3), np.uint8)
    rgb[:] = _GRID_UNKNOWN
    base_layer = sample = None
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
        sample = data[np.ix_(np.clip(iy,0,h-1), np.clip(ix,0,w-1))]
        return np.where(valid, sample, -1)

    if base_grid is not None:
        base_layer = sample_layer(base_grid)
        # map_server convention: 0 occupied, 254 free, otherwise unknown.
        # Render with the exact same unified palette as the live navigation grid
        # so static obstacles are consistently purple (never mixed black + purple).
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
            # No planner reachability grid: do not pretend every known-free cell
            # is unreachable. Mark it as not assessed.
            rgb[known] = _GRID_UNASSESSED
        else:
            rgb[known & ~covered] = _GRID_UNASSESSED
            rgb[(current == 0) if mapping else (known & covered & (search == 0))] = _GRID_REACHABLE
    rgb[obstacles] = ref_color
    rgb[current == 100] = live_color
    return rgb


def _goal_footprint_status(goal_xy, yaw, envelope, grids):
    """Return free/blocked/unknown for the goal footprint against reference/live grids."""
    if goal_xy is None or not envelope or not grids:
        return None
    from n01_live_navigation.robot_footprint import polygon_hits
    layers = [layer for layer in grids if layer is not None]
    if not layers:
        return 'unknown'
    res = layers[0][3]
    verts = envelope.get('vertices_m')
    scaled = yaw * 64 / (2 * math.pi)
    heading = math.copysign(math.floor(abs(scaled) + .5), scaled) * 2 * math.pi / 64
    c, sn = math.cos(heading), math.sin(heading)
    if verts:
        polygon = np.asarray(verts) @ np.array([[c, sn], [-sn, c]])
        margin = float(envelope.get('environment_margin_m', 0.))
        extent = int(np.ceil((np.abs(polygon).max() + margin) / res))
        axis = np.arange(-extent, extent + 1) * res
        offsets = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2)
        offsets = offsets[polygon_hits(offsets, polygon, margin)]
    else:
        centers = envelope.get('centers_x_m')
        if not centers:
            return 'unknown'
        radius = float(envelope.get('radius_m', 0.))
        axis = np.arange(-math.ceil(radius/res), math.ceil(radius/res)+1) * res
        disk = np.stack(np.meshgrid(axis, axis), axis=-1).reshape(-1, 2)
        disk = disk[np.linalg.norm(disk, axis=1) <= radius]
        offsets = np.concatenate([disk + [x*math.cos(yaw), x*math.sin(yaw)] for x in centers])
    points = offsets + goal_xy
    states = np.full(len(points), -1, dtype=np.int8)
    for data, ox, oy, resolution, *_ in layers:
        x, y = np.floor((points - [ox, oy]) / resolution).astype(int).T
        inside = (x >= 0) & (y >= 0) & (x < data.shape[1]) & (y < data.shape[0])
        idx = np.flatnonzero(inside)
        values = data[y[idx], x[idx]]
        known = values >= 0
        states[idx[known]] = values[known]
    if np.any(states == 100):
        return 'blocked'
    return 'free' if len(states) and np.all(states == 0) else 'unknown'


def _envelope_conflict_cells(pose, yaw, envelope, grids, global_grid=None, max_cells=800):
    """Return obstacle cells under the footprint, with layer names."""
    if pose is None or not envelope:
        return []
    verts = envelope.get('vertices_m') or []
    centers = envelope.get('centers_x_m') or []
    radius = float(envelope.get('radius_m') or 0.0)
    if not verts and centers:
        verts = []
        for off in centers:
            for k in range(24):
                a = 2*math.pi*k/24
                verts.append([off + radius*math.cos(a), radius*math.sin(a)])
    if not verts:
        return []
    poly = np.asarray(verts, float)
    c, s = math.cos(yaw), math.sin(yaw)
    world = poly @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2], float)
    lo, hi = world.min(axis=0), world.max(axis=0)
    step = .05
    layers = []
    for layer in (grids or []):
        if layer is not None:
            layers.append(layer)
    if global_grid is not None:
        layers.append(global_grid)
    cells = []
    for x in np.arange(lo[0], hi[0]+step, step):
        for y in np.arange(lo[1], hi[1]+step, step):
            inside = False
            j = len(world)-1
            for i in range(len(world)):
                xi, yi = world[i]; xj, yj = world[j]
                if (yi > y) != (yj > y) and x < (xj-xi)*(y-yi)/(yj-yi+1e-12)+xi:
                    inside = not inside
                j = i
            if not inside:
                continue
            layer = None
            for k, item in enumerate(layers):
                data, ox, oy, res = item[0], item[1], item[2], item[3]
                ix = int(math.floor((x-ox)/res)); iy = int(math.floor((y-oy)/res))
                if 0 <= iy < data.shape[0] and 0 <= ix < data.shape[1] and int(data[iy, ix]) == 100:
                    layer = ('static' if k == 0 else 'live' if k == 1 else 'global')
                    break
            if layer:
                cells.append((float(x), float(y), layer, float(math.hypot(x-pose[0], y-pose[1]))))
    if not cells:
        # Inflation can fail the envelope while raw cells sit just outside the
        # polygon. Show the nearest occupied cells instead of an empty overlay.
        for k, item in enumerate(layers):
            data, ox, oy, res = item[0], item[1], item[2], item[3]
            ix0 = int(math.floor((pose[0]-.8-ox)/res)); ix1 = int(math.floor((pose[0]+.8-ox)/res))
            iy0 = int(math.floor((pose[1]-.8-oy)/res)); iy1 = int(math.floor((pose[1]+.8-oy)/res))
            for iy in range(max(0, iy0), min(data.shape[0], iy1+1)):
                for ix in range(max(0, ix0), min(data.shape[1], ix1+1)):
                    if int(data[iy, ix]) != 100:
                        continue
                    x = ox + (ix+.5)*res; y = oy + (iy+.5)*res
                    d = float(math.hypot(x-pose[0], y-pose[1]))
                    if d <= .8:
                        cells.append((float(x), float(y),
                                      'static' if k == 0 else 'live' if k == 1 else 'global', d))
    cells.sort(key=lambda c: c[3])
    return cells[:max_cells]


def _render_occupancy_frame(grids, view, ground, pose, _pose_z, observed,
                            inflated, model_polygons, envelope, trail, goal_xy,
                            plan_xy, plan_active, goal_failed, global_xy,
                            global_active, trail_on, blocked, goal_yaw=0.0,
                            style=None, max_n=GRID_MAX_N,
                            missed_on=False, lidar_ring_on=False, *, layers=None,
                            arrow_yaw=None, planning_status=None, global_grid=None,
                            snapshot=None, margin=None, current_goal=0):
    layers = layers or {}
    _pstatus = planning_status or {}
    ref, live = grids if grids else (None, None)
    ref_color, live_color = (style[0], style[1]) if style else (_GRID_REF, _GRID_LIVE)
    if margin is not None and envelope:
        envelope = dict(envelope, environment_margin_m=margin)
    base = global_grid if global_grid is not None else ref
    if snapshot is not None and time.monotonic() - snapshot[4] < 3.:
        goal_fp = _goal_footprint_status(goal_xy, goal_yaw, envelope, (snapshot,))
    else:
        goal_fp = _goal_footprint_status(goal_xy, goal_yaw, envelope, (base, live))
        if goal_fp == 'free':
            goal_fp = 'unknown'
    rgb = _project_occupancy(ref, live, view, max_n, ref_color, live_color,
                             layers.get('pts'), pose[:2] if pose is not None else None,
                             layers.get("global"), layers.get("search"),
                             layers.get("mode") == "建图",
                             base_grid=layers.get('base_grid'))
    _reason = str(_pstatus.get('reason') or _pstatus.get('global_reason') or _pstatus.get('local_reason') or '')
    # A failure belongs to one goal. As soon as the operator picks or sends a
    # different goal, the old highlight must disappear instead of following the
    # new preview.
    _status_goal = int(_pstatus.get('goal_id', 0) or 0)
    _final_goal = _pstatus.get('final_goal')
    _goal_matches = True
    if goal_xy is not None and isinstance(_final_goal, (list, tuple)) and len(_final_goal) >= 2:
        try:
            _goal_matches = math.hypot(float(goal_xy[0])-float(_final_goal[0]),
                                       float(goal_xy[1])-float(_final_goal[1])) <= .10
        except (TypeError, ValueError):
            _goal_matches = False
    if _status_goal not in (0, current_goal) or not _goal_matches:
        _reason = ''
    _conflict = []
    try:
        if _reason.startswith('start_'):
            _start_yaw = float(pose[2]) if pose is not None else goal_yaw
            _conflict = _envelope_conflict_cells(pose, _start_yaw,
                                                 envelope, (ref, live), global_grid)
        elif _reason.startswith('goal_'):
            if goal_xy is not None:
                _conflict = _envelope_conflict_cells((goal_xy[0], goal_xy[1]),
                                                     goal_yaw, envelope, (ref, live), global_grid)
    except Exception:  # noqa: BLE001
        _conflict = []
    zmin, zmax = ground + GROUND_CLEARANCE_M, ground + 1.60
    return _finish_frame(rgb, view, ground, pose, _pose_z, observed, inflated,
                         model_polygons, envelope, trail, goal_xy, plan_xy,
                         plan_active, goal_failed, global_xy, global_active,
                         trail_on, None, blocked, zmin, zmax, goal_yaw, goal_fp, _conflict,
                         base_boundary=layers.get('base_boundary'),
                         missed_on=missed_on, lidar_ring_on=lidar_ring_on,
                         layers=layers, arrow_yaw=arrow_yaw)


def _mapping_3d_revision(cache, now: float, point_cell_count: int,
                         plane_bucket: tuple[float, float, float],
                         force: bool = False):
    """Return a stable map revision unless the low-power rebuild gate opens."""
    previous = cache.get("map_3d_mapping_revision")
    previous_count = int(cache.get("map_3d_mapping_count", 0))
    elapsed = now - cache.get("map_3d_mapping_compile_s", -math.inf)
    change = abs(point_cell_count - previous_count) / max(1, previous_count)
    rebuild = force or previous is None or (elapsed >= 6.0 and change >= 0.05)
    if not rebuild:
        return previous, False
    generation = int(cache.get("map_3d_mapping_generation", 0)) + 1
    return ("mapping", generation, plane_bucket), True
