"""Offline occupancy world, ray casting and conservative robot collision checks."""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt


@dataclass
class DynamicObstacle:
    kind: str
    x: float
    y: float
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    appear_s: float = 0.0
    disappear_s: float = float("inf")
    name: str = ""

    def active(self, elapsed_s: float) -> bool:
        return self.appear_s <= elapsed_s < self.disappear_s

    def pose_at(self, elapsed_s: float):
        dt = max(0.0, elapsed_s - self.appear_s)
        return self.x + self.vx * dt, self.y + self.vy * dt, self.yaw

    @property
    def dimensions(self):
        if self.kind == "pedestrian":
            return 0.50, 0.50
        if self.kind == "agv":
            return 1.16, 0.57
        if self.kind == "temp_pallet":
            return 1.20, 0.80
        raise ValueError("unsupported dynamic obstacle kind: " + self.kind)

    @classmethod
    def from_dict(cls, value):
        allowed = {f.name for f in cls.__dataclass_fields__.values()}
        return cls(**{k: v for k, v in value.items() if k in allowed})


class MapWorld:
    """Map-server-compatible PGM world (array row zero is the world bottom)."""

    DEFAULT_FOOTPRINT = np.array([
        [-0.58, -0.285], [0.58, -0.285], [0.58, 0.285], [-0.58, 0.285]
    ], dtype=float)

    def __init__(self, pgm_path, metadata_path=None, footprint_path=None,
                 obstacles: Optional[Iterable[DynamicObstacle]] = None):
        self.pgm_path = Path(pgm_path)
        self.metadata_path = Path(metadata_path or self.pgm_path.with_suffix(".json"))
        self.metadata = json.loads(self.metadata_path.read_text(encoding="utf-8"))
        self.resolution = float(self.metadata["resolution_m"])
        self.origin = np.asarray(self.metadata["origin"][:2], dtype=float)
        self.ground_plane = np.asarray(
            self.metadata.get("ground_plane", [0.0, 0.0, 0.0]), dtype=float)
        if self.resolution <= 0 or self.origin.shape != (2,) or self.ground_plane.shape != (3,):
            raise ValueError("invalid map metadata")
        self.grid = np.flipud(np.asarray(Image.open(self.pgm_path).convert("L"), dtype=np.uint8))
        if self.grid.ndim != 2:
            raise ValueError("PGM must be a two-dimensional grayscale image")
        self.occupied = self.grid <= 50
        self.free = self.grid >= 250
        self.unknown = ~(self.occupied | self.free)
        self.height, self.width = self.grid.shape
        # Clearance is distance to either a wall or unknown/outside boundary.
        self.clearance = distance_transform_edt(self.free) * self.resolution
        self.footprint = self._load_footprint(footprint_path)
        self.obstacles = list(obstacles or [])

    def _load_footprint(self, path):
        if not path:
            return self.DEFAULT_FOOTPRINT.copy()
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        vertices = np.asarray(data["footprint_vertices_base_link_m"], dtype=float)
        if vertices.ndim != 2 or vertices.shape[1] != 2 or len(vertices) < 3:
            raise ValueError("invalid footprint JSON")
        return vertices

    def ground_z(self, x, y):
        a, b, c = self.ground_plane
        return a * np.asarray(x) + b * np.asarray(y) + c

    def world_to_cell(self, x, y):
        ix = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(np.int64)
        iy = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(np.int64)
        return ix, iy

    def cell_to_world(self, ix, iy):
        return (self.origin[0] + (np.asarray(ix) + 0.5) * self.resolution,
                self.origin[1] + (np.asarray(iy) + 0.5) * self.resolution)

    def _cell_values(self, x, y):
        ix, iy = self.world_to_cell(x, y)
        ix, iy = np.broadcast_arrays(ix, iy)
        inside = (ix >= 0) & (iy >= 0) & (ix < self.width) & (iy < self.height)
        values = np.full(ix.shape, 205, dtype=np.uint8)
        values[inside] = self.grid[iy[inside], ix[inside]]
        return values, inside, ix, iy

    @staticmethod
    def _points_in_polygon(points, polygon):
        p = np.asarray(points, dtype=float).reshape(-1, 2)
        v = np.asarray(polygon, dtype=float)
        inside = np.zeros(len(p), dtype=bool)
        j = len(v) - 1
        for i in range(len(v)):
            cross = ((v[i, 1] > p[:, 1]) != (v[j, 1] > p[:, 1]))
            xcut = (v[j, 0] - v[i, 0]) * (p[:, 1] - v[i, 1]) / (
                v[j, 1] - v[i, 1] + 1e-30) + v[i, 0]
            inside ^= cross & (p[:, 0] < xcut)
            j = i
        return inside

    def footprint_polygon(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        return self.footprint @ rotation.T + np.array([x, y])

    def _footprint_samples(self, polygon):
        # Dense cell-centre sampling catches narrow walls as well as vertices/edges.
        lo, hi = polygon.min(axis=0), polygon.max(axis=0)
        xs = np.arange(lo[0], hi[0] + self.resolution * 0.5, self.resolution * 0.5)
        ys = np.arange(lo[1], hi[1] + self.resolution * 0.5, self.resolution * 0.5)
        xx, yy = np.meshgrid(xs, ys)
        q = np.column_stack((xx.ravel(), yy.ravel()))
        return np.vstack((q[self._points_in_polygon(q, polygon)], polygon))

    def _dynamic_contains(self, points, obstacle, elapsed_s, padding=0.0):
        x, y, yaw = obstacle.pose_at(elapsed_s)
        p = np.asarray(points) - np.array([x, y])
        c, s = math.cos(yaw), math.sin(yaw)
        local = p @ np.array([[c, -s], [s, c]])
        if obstacle.kind == "pedestrian":
            return np.sum(local * local, axis=1) <= (0.25 + padding) ** 2
        length, width = obstacle.dimensions
        return ((np.abs(local[:, 0]) <= length / 2 + padding) &
                (np.abs(local[:, 1]) <= width / 2 + padding))

    def check_robot_state(self, x, y, yaw, elapsed_s=0.0):
        polygon = self.footprint_polygon(x, y, yaw)
        samples = self._footprint_samples(polygon)
        values, inside, ix, iy = self._cell_values(samples[:, 0], samples[:, 1])
        collision_static = bool(np.any(values <= 50))
        out_of_boundary = bool(np.any(~inside) or np.any((values > 50) & (values < 250)))
        collision_dynamic = any(
            obstacle.active(elapsed_s) and np.any(self._dynamic_contains(samples, obstacle, elapsed_s))
            for obstacle in self.obstacles)
        valid = inside & (values >= 250)
        map_clearance = 0.0
        if np.any(valid):
            map_clearance = float(np.min(self.clearance[iy[valid], ix[valid]]))
        if not np.all(valid):
            map_clearance = 0.0
        dynamic_clearance = float("inf")
        centre = np.array([[x, y]])
        robot_radius = float(np.max(np.linalg.norm(self.footprint, axis=1)))
        for obstacle in self.obstacles:
            if not obstacle.active(elapsed_s):
                continue
            ox, oy, _ = obstacle.pose_at(elapsed_s)
            length, width = obstacle.dimensions
            dynamic_clearance = min(dynamic_clearance,
                math.hypot(x - ox, y - oy) - robot_radius - 0.5 * math.hypot(length, width))
        return collision_static, collision_dynamic, out_of_boundary, max(
            0.0, min(map_clearance, dynamic_clearance))

    def raycast(self, x, y, yaw=0.0, elapsed_s=0.0, rays=360, max_range=15.0,
                include_floor=True):
        """Return map-frame XYZ float32 points at the nearest static/dynamic hits."""
        angles = yaw + np.arange(rays, dtype=float) * (2.0 * math.pi / rays)
        step = self.resolution * 0.4
        distances = np.arange(step, max_range + step * 0.5, step)
        xx = x + np.cos(angles)[:, None] * distances[None, :]
        yy = y + np.sin(angles)[:, None] * distances[None, :]
        values, inside, _, _ = self._cell_values(xx, yy)
        hits = inside & (values <= 50)
        for obstacle in self.obstacles:
            if obstacle.active(elapsed_s):
                flat = np.column_stack((xx.ravel(), yy.ravel()))
                hits |= self._dynamic_contains(flat, obstacle, elapsed_s).reshape(xx.shape)
        any_hit = hits.any(axis=1)
        first = np.argmax(hits, axis=1)
        hit_d = distances[first[any_hit]]
        hit_a = angles[any_hit]
        hx = x + np.cos(hit_a) * hit_d
        hy = y + np.sin(hit_a) * hit_d
        ground = self.ground_z(hx, hy)
        rings = [np.column_stack((hx, hy, ground + z)) for z in (0.15, 0.65, 1.20)]
        if include_floor:
            pick = np.arange(0, rays, max(1, rays // 45))
            floor_d = np.where(any_hit, distances[first], max_range)[pick] * 0.92
            fx = x + np.cos(angles[pick]) * floor_d
            fy = y + np.sin(angles[pick]) * floor_d
            rings.append(np.column_stack((fx, fy, self.ground_z(fx, fy) + 0.01)))
        return np.vstack(rings).astype(np.float32) if rings else np.empty((0, 3), np.float32)

    def safe_cells(self, min_clearance_m=0.85):
        iy, ix = np.nonzero(self.free & (self.clearance >= min_clearance_m))
        x, y = self.cell_to_world(ix, iy)
        return np.column_stack((x, y))

    def verify_pose(self, pose, min_clearance_m=0.85):
        x, y = float(pose[0]), float(pose[1])
        values, inside, ix, iy = self._cell_values([x], [y])
        clearance = float(self.clearance[iy[0], ix[0]]) if inside[0] and values[0] >= 250 else 0.0
        state = self.check_robot_state(x, y, float(pose[2] if len(pose) > 2 else 0.0))
        return {"safe": not any(state[:3]) and clearance >= min_clearance_m,
                "clearance_m": clearance, "cell_value": int(values[0]), "state": state}
