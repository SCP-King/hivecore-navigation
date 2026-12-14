"""Chaikin centerlines and grid geometry for curved corridors."""
from operator import index

import numpy as np


def smooth_polyline(control_points, iterations=3):
    """Approximate the C1 Chaikin limit with fixed endpoints and no overshoot."""
    points = np.array(control_points, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 2 or len(points) < 2
            or not np.isfinite(points).all()):
        raise ValueError("control_points must contain at least two finite XY points")
    iterations = index(iterations)
    if iterations < 0:
        raise ValueError("iterations must be nonnegative")
    for _ in range(iterations if len(points) > 2 else 0):
        start, end = points[:-1], points[1:]
        refined = np.empty((2 * len(points), 2))
        refined[0], refined[-1] = points[0], points[-1]
        refined[1:-1:2] = 0.75 * start + 0.25 * end
        refined[2:-1:2] = 0.25 * start + 0.75 * end
        points = refined
    return points


def _corridor_cells(points, starts, steps, padding, x, y):
    low = points.min(axis=0) - padding
    high = points.max(axis=0) + padding
    left, right = x.searchsorted(low[0]), x.searchsorted(high[0], side="right")
    bottom, top = y.searchsorted(low[1]), y.searchsorted(high[1], side="right")
    area = np.s_[bottom:top, left:right]
    xx, yy = x[None, left:right], y[bottom:top, None]
    distance_sq = np.full((top - bottom, right - left), np.inf)
    for (x0, y0), (dx, dy) in zip(starts, steps):
        rx, ry = xx - x0, yy - y0
        t = np.clip((rx * dx + ry * dy) / (dx * dx + dy * dy), 0, 1)
        np.minimum(distance_sq, (rx - t * dx)**2 + (ry - t * dy)**2, out=distance_sq)
    return area, distance_sq


def occupied_wall_segments(walls, grid, x, y):
    """Keep segments whose midpoints fall in occupied cells of the final grid."""
    if not walls:
        return []
    midpoints = (np.asarray([wall["p0"] for wall in walls])
                 + np.asarray([wall["p1"] for wall in walls])) / 2
    dx = (x[-1] - x[0]) / (len(x) - 1) if len(x) > 1 else 0
    dy = (y[-1] - y[0]) / (len(y) - 1) if len(y) > 1 else 0
    dx, dy = dx or dy or 1.0, dy or dx or 1.0
    ix, iy = np.floor((midpoints - [x[0] - dx / 2, y[0] - dy / 2]) / [dx, dy]).astype(int).T
    inside = (0 <= ix) & (ix < len(x)) & (0 <= iy) & (iy < len(y))
    inside[inside] = grid[iy[inside], ix[inside]] == 0
    return [wall for wall, keep in zip(walls, inside) if keep]


def rasterize_curved_corridors(corridors, grid, heights, x, y, default_height, *,
                              filter_walls=True):
    """Add walls, then open every channel. Defer marker filtering for later solids."""
    channels, walls, lanes = [], [], []
    for corridor in corridors:
        points = smooth_polyline(corridor["control_points"], corridor.get("iterations", 3))
        radius = float(corridor["width_m"]) / 2
        thickness = float(corridor.get("wall_thickness_m", 0.45))
        height = float(corridor.get("height_m", default_height))
        sizes = np.array([radius, thickness, height])
        if not (np.isfinite(sizes).all() and (sizes > 0).all()):
            raise ValueError("corridor width, wall thickness and height must be finite and positive")
        steps = np.diff(points, axis=0)
        nonzero = np.any(steps != 0, axis=1)
        starts, steps = points[:-1][nonzero], steps[nonzero]
        if not len(steps):
            raise ValueError("curved corridor requires distinct control points")

        padding = radius + thickness
        area, distance_sq = _corridor_cells(points, starts, steps, padding, x, y)
        cells, levels = grid[area], heights[area]
        channel = distance_sq <= radius**2
        wall = ~channel & (distance_sq <= padding**2) & (cells != 254)
        cells[wall] = 0
        levels[wall] = np.maximum(levels[wall], height)
        channels.append((area, channel))

        normals = steps[:, [1, 0]] * [-1, 1] / np.linalg.norm(steps, axis=1)[:, None]
        offsets = normals * (radius + thickness / 2)
        for side in (-1, 1):
            edges = starts + side * offsets
            walls.extend({"p0": a, "p1": b, "thickness_m": thickness, "height_m": height}
                         for a, b in zip(edges.tolist(), (edges + steps).tolist()))
        lanes.append({"points": points.tolist(), "width_m": 0.10, "color": "#F3CB35"})

    for area, channel in channels:
        grid[area][channel] = 254
        heights[area][channel] = 0.0
    if filter_walls:
        walls = occupied_wall_segments(walls, grid, x, y)
    return walls, lanes
