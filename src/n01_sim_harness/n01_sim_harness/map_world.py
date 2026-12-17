"""Offline occupancy world, ray casting and conservative robot collision checks."""
from __future__ import annotations

import json
import math
from bisect import bisect_right
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, NamedTuple, Optional

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

from .map_builder import ground_coefficients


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
    length_m: Optional[float] = None
    width_m: Optional[float] = None
    trigger_robot_y_min: Optional[float] = None
    max_travel_s: Optional[float] = None
    trigger_robot_y_max: Optional[float] = None
    trigger_robot_x_min: Optional[float] = None
    trigger_robot_x_max: Optional[float] = None
    waypoints: tuple[tuple[float, float], ...] = ()
    speed_mps: float = 0.0
    loop: bool = False
    urdf_model: str = ""
    present_before_trigger: bool = False
    yield_distance_m: float = 0.0
    triggered_at_s: Optional[float] = field(default=None, init=False)
    paused_s: float = field(default=0.0, init=False)
    yielding: bool = field(default=False, init=False)

    def __post_init__(self) -> None:
        if not self.urdf_model:
            self.urdf_model = {"r3_agv": "r3", "pedestrian": "human_3d"}.get(self.kind, "")

    @property
    def trigger_limits(self) -> tuple[tuple[Optional[float], Optional[float]], ...]:
        return ((self.trigger_robot_x_min, self.trigger_robot_x_max),
                (self.trigger_robot_y_min, self.trigger_robot_y_max))

    @property
    def has_trigger(self) -> bool:
        return any(limit is not None for pair in self.trigger_limits for limit in pair)

    @property
    def activation_s(self) -> Optional[float]:
        return self.triggered_at_s if self.has_trigger else self.appear_s

    def active(self, elapsed_s: float) -> bool:
        activation = self.activation_s
        return (activation is not None and activation <= elapsed_s < self.disappear_s
                and (self.max_travel_s is None or elapsed_s - activation < self.max_travel_s))

    def present(self, elapsed_s: float) -> bool:
        waiting = (self.present_before_trigger and self.has_trigger
                   and (self.triggered_at_s is None or elapsed_s < self.triggered_at_s)
                   and self.appear_s <= elapsed_s < self.disappear_s)
        return waiting or self.active(elapsed_s)

    def kinematics_at(self, elapsed_s: float) -> tuple[float, float, float, float, float, float]:
        """Return position, heading, world-frame velocity, and cumulative travel."""
        activation = self.activation_s
        travel_s = 0.0 if activation is None else max(0.0, elapsed_s - activation - self.paused_s)
        moving = self.active(elapsed_s) and not self.yielding
        if self.max_travel_s is not None:
            travel_s = min(travel_s, self.max_travel_s)
        if self.waypoints and self.speed_mps > 0:
            if activation is not None:
                travel_s = min(travel_s, max(0.0, self.disappear_s - activation))
            return self._waypoint_kinematics(travel_s * self.speed_mps, moving)
        return (self.x + self.vx * travel_s, self.y + self.vy * travel_s, self.yaw,
                self.vx if moving else 0.0, self.vy if moving else 0.0,
                math.hypot(self.vx, self.vy) * travel_s)

    def _waypoint_kinematics(
        self, distance: float, moving: bool,
    ) -> tuple[float, float, float, float, float, float]:
        points = self.waypoints + self.waypoints[:1] if self.loop else self.waypoints
        segments = []
        ends = []
        for start, end in zip(points, points[1:]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if length > 0:
                segments.append((start, dx / length, dy / length))
                ends.append((ends[-1] if ends else 0.0) + length)
        if not segments:
            return (*points[0], self.yaw, 0.0, 0.0, 0.0)

        path_length = ends[-1]
        distance = distance if self.loop else min(distance, path_length)
        offset = distance % path_length if self.loop else distance
        index = min(bisect_right(ends, offset), len(segments) - 1)
        start, ux, uy = segments[index]
        yaw = math.atan2(uy, ux)
        if not self.loop and distance == path_length:
            return (*points[-1], yaw, 0.0, 0.0, distance)

        offset -= ends[index - 1] if index else 0.0
        speed = self.speed_mps if moving else 0.0
        return (start[0] + ux * offset, start[1] + uy * offset, yaw,
                ux * speed, uy * speed, distance)

    def pose_at(self, elapsed_s: float) -> tuple[float, float, float]:
        x, y, yaw, *_ = self.kinematics_at(elapsed_s)
        return x, y, yaw

    @property
    def dimensions(self):
        length, width = {"pedestrian": (0.50, 0.50), "agv": (1.16, 0.57),
                         "r3_agv": (1.16, 0.57), "temp_pallet": (1.20, 0.80)}[self.kind]
        return (length if self.length_m is None else self.length_m,
                width if self.width_m is None else self.width_m)

    @property
    def circular(self):
        length, width = self.dimensions
        return self.kind == "pedestrian" and length == width

    @classmethod
    def from_dict(cls, value: dict[str, Any]) -> DynamicObstacle:
        allowed = {f.name for f in cls.__dataclass_fields__.values() if f.init}
        fields = {k: v for k, v in value.items() if k in allowed}
        if "waypoints" in fields:
            fields["waypoints"] = tuple((float(x), float(y)) for x, y in fields["waypoints"])
            if fields["waypoints"]:
                x, y = fields["waypoints"][0]
                fields.setdefault("x", x)
                fields.setdefault("y", y)
        return cls(**fields)


class RobotState(NamedTuple):
    collision_static: bool
    collision_dynamic: bool
    out_of_boundary: bool
    min_clearance_m: float
    min_dynamic_dist_m: float
    dynamic_clearance_m: float
    triggered_obstacle_nearby: bool


class MapWorld:
    """Map-server-compatible PGM world (array row zero is the world bottom)."""

    DEFAULT_FOOTPRINT = np.array([
        [-0.58, -0.285], [0.58, -0.285], [0.58, 0.285], [-0.58, 0.285]
    ], dtype=float)

    def __init__(self, pgm_path, metadata_path=None, footprint_path=None,
                 obstacles: Optional[Iterable[DynamicObstacle]] = None, footprint_mode="json"):
        self.pgm_path = Path(pgm_path)
        self.metadata_path = Path(metadata_path or self.pgm_path.with_suffix(".json"))
        self.metadata = json.loads(self.metadata_path.read_text(encoding="utf-8"))
        self.resolution = float(self.metadata["resolution_m"])
        self.origin = np.asarray(self.metadata["origin"][:2], dtype=float)
        self.ground_plane = np.asarray(ground_coefficients(self.metadata))
        if self.resolution <= 0 or self.origin.shape != (2,):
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
        self.footprint_mode = footprint_mode
        if footprint_mode == "urdf_exact":
            from .sim_footprint import LiveHull
            self.live_hull = LiveHull()
            self.footprint = self.live_hull(np.zeros(4))
        elif footprint_mode == "json":
            self.footprint = self._load_footprint(footprint_path)
        else:
            raise ValueError(f"unknown footprint mode {footprint_mode}")
        self.obstacles = list(obstacles or [])

    def snapshot_obstacles(self, elapsed_s: float) -> list[dict[str, Any]]:
        """Expose each actor's pose, footprint, and animation state."""
        result = []
        for item in self.obstacles:
            x, y, yaw, vx, vy, distance = item.kinematics_at(elapsed_s)
            length, width = item.dimensions
            actor = {
                "name": item.name, "kind": item.kind, "pose": (x, y, yaw),
                "length_m": length, "width_m": width, "vx": vx, "vy": vy,
                "speed_mps": math.hypot(vx, vy), "distance_travelled_m": distance,
                "urdf_model": item.urdf_model, "active": item.present(elapsed_s),
            }
            if item.yielding:
                actor["yielding"] = True
            result.append(actor)
        return result

    def update_triggers(
        self, robot_x: float, robot_y: float, elapsed_s: float, dt: float = 0.0,
    ) -> bool:
        """Latch robot-relative triggers, update yielding, and report new activations."""
        activated = False
        for obstacle in self.obstacles:
            if not obstacle.has_trigger or obstacle.triggered_at_s is not None:
                continue
            inside = all((lower is None or coordinate >= lower)
                         and (upper is None or coordinate <= upper)
                         for coordinate, (lower, upper) in zip(
                             (robot_x, robot_y), obstacle.trigger_limits))
            if inside and obstacle.appear_s <= elapsed_s < obstacle.disappear_s:
                obstacle.triggered_at_s = elapsed_s
                activated = True
        if dt > 0.0:
            for obstacle in self.obstacles:
                if obstacle.yield_distance_m <= 0.0 or not obstacle.active(elapsed_s):
                    continue
                ax, ay, ayaw, *_ = obstacle.kinematics_at(elapsed_s)
                dx, dy = robot_x - ax, robot_y - ay
                dist = math.hypot(dx, dy)
                cos_ahead = (dx * math.cos(ayaw) + dy * math.sin(ayaw)) / max(dist, 1e-6)
                obstacle.yielding = dist < obstacle.yield_distance_m and cos_ahead > 0.20
                if obstacle.yielding:
                    obstacle.paused_s += dt
        return activated

    @staticmethod
    def _load_footprint(path):
        if not path:
            return MapWorld.DEFAULT_FOOTPRINT.copy()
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

    def footprint_polygon(self, x, y, yaw, footprint_override=None):
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s], [s, c]])
        vertices = self.footprint if footprint_override is None else np.asarray(footprint_override)
        return vertices @ rotation.T + np.array([x, y])

    def _footprint_samples(self, polygon):
        # Dense cell-centre sampling catches narrow walls as well as vertices/edges.
        lo, hi = polygon.min(axis=0), polygon.max(axis=0)
        xs = np.arange(lo[0], hi[0] + self.resolution * 0.5, self.resolution * 0.5)
        ys = np.arange(lo[1], hi[1] + self.resolution * 0.5, self.resolution * 0.5)
        xx, yy = np.meshgrid(xs, ys)
        q = np.column_stack((xx.ravel(), yy.ravel()))
        return np.vstack((q[self._points_in_polygon(q, polygon)], polygon))

    @staticmethod
    def _obstacle_local(points, obstacle, elapsed_s):
        x, y, yaw = obstacle.pose_at(elapsed_s)
        p = np.asarray(points) - np.array([x, y])
        c, s = math.cos(yaw), math.sin(yaw)
        return p @ np.array([[c, -s], [s, c]])

    def _dynamic_contains(self, points, obstacle, elapsed_s):
        x, y, yaw = obstacle.pose_at(elapsed_s)
        dx, dy = points[..., 0] - x, points[..., 1] - y
        length, width = obstacle.dimensions
        if obstacle.circular:
            return dx * dx + dy * dy <= (width / 2) ** 2
        c, s = math.cos(yaw), math.sin(yaw)
        return (np.abs(c * dx + s * dy) <= length / 2) & (np.abs(c * dy - s * dx) <= width / 2)

    @staticmethod
    def _point_polygon_edge_distance(points, polygon):
        edges = np.roll(polygon, -1, axis=0) - polygon
        delta = points[:, None, :] - polygon
        lengths_squared = np.sum(edges * edges, axis=1)
        fraction = np.divide(np.sum(delta * edges, axis=2), lengths_squared,
                             out=np.zeros(delta.shape[:2]), where=lengths_squared > 0)
        return float(np.min(np.linalg.norm(
            delta - np.clip(fraction, 0, 1)[..., None] * edges, axis=2)))

    def _dynamic_surface_distances(self, centre, polygon, obstacle, elapsed_s):
        """Return robot-centre and footprint distances to the obstacle surface."""
        local = self._obstacle_local(np.vstack((centre, polygon)), obstacle, elapsed_s)
        centre, polygon = local[0], local[1:]
        length, width = obstacle.dimensions
        if obstacle.circular:
            origin = np.zeros((1, 2))
            distance = (0.0 if self._points_in_polygon(origin, polygon)[0]
                        else self._point_polygon_edge_distance(origin, polygon))
            return max(0.0, np.linalg.norm(centre) - width / 2), max(0.0, distance - width / 2)

        half = np.array([length, width]) / 2
        centre_distance = float(np.linalg.norm(np.maximum(np.abs(centre) - half, 0.0)))
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * half
        vertex_distances = np.linalg.norm(np.maximum(np.abs(polygon) - half, 0.0), axis=1)
        if np.any(vertex_distances == 0.0) or np.any(self._points_in_polygon(corners, polygon)):
            return centre_distance, 0.0
        # Detect crossing edges even when neither polygon contains a vertex of the other.
        ends = np.roll(polygon, -1, axis=0)
        for axis in (0, 1):
            other = 1 - axis
            for side in (-half[axis], half[axis]):
                crossing = ((polygon[:, axis] <= side) & (ends[:, axis] >= side) |
                            (polygon[:, axis] >= side) & (ends[:, axis] <= side))
                start, end = polygon[crossing], ends[crossing]
                span = end[:, axis] - start[:, axis]
                fraction = np.divide(side - start[:, axis], span,
                                     out=np.zeros_like(span), where=span != 0)
                if np.any(np.abs(start[:, other] + fraction * (end[:, other] - start[:, other]))
                          <= half[other]):
                    return centre_distance, 0.0
        return centre_distance, min(float(np.min(vertex_distances)),
                                    self._point_polygon_edge_distance(corners, polygon))

    def check_robot_state(self, x, y, yaw, elapsed_s=0.0, footprint_override=None):
        polygon = self.footprint_polygon(x, y, yaw, footprint_override)
        samples = self._footprint_samples(polygon)
        values, inside, ix, iy = self._cell_values(samples[:, 0], samples[:, 1])
        collision_static = bool(np.any(values <= 50))
        out_of_boundary = bool(np.any(~inside) or np.any((values > 50) & (values < 250)))
        valid = inside & (values >= 250)
        map_clearance = 0.0
        if np.any(valid):
            map_clearance = float(np.min(self.clearance[iy[valid], ix[valid]]))
        if not np.all(valid):
            map_clearance = 0.0
        dynamic_clearance = float("inf")
        min_dynamic_dist = float("inf")
        triggered_nearby = False
        for obstacle in self.obstacles:
            if not obstacle.present(elapsed_s):
                continue
            distance, clearance = self._dynamic_surface_distances([x, y], polygon, obstacle, elapsed_s)
            dynamic_clearance = min(dynamic_clearance, clearance)
            min_dynamic_dist = min(min_dynamic_dist, distance)
            triggered_nearby |= bool(obstacle.triggered_at_s is not None and distance < 3.0)
        return RobotState(collision_static, dynamic_clearance <= 1e-9, out_of_boundary,
                          min(map_clearance, dynamic_clearance), min_dynamic_dist,
                          dynamic_clearance, triggered_nearby)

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
        ray_points = None
        for obstacle in self.obstacles:
            if obstacle.present(elapsed_s):
                if ray_points is None:
                    ray_points = np.stack((xx, yy), axis=-1)
                hits |= self._dynamic_contains(ray_points, obstacle, elapsed_s)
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
