"""Compile static map layers into compact, cached binary STL assets."""

from __future__ import annotations

import hashlib
import json
import os
import struct
import threading
import uuid
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy.ndimage import binary_closing, binary_dilation, binary_fill_holes, label

_MAP_COMPILE_LOCK = threading.Lock()


def write_binary_stl(path: Path | str, vertices_Nx3: Any, triangles_Mx3: Any) -> None:
    """Write indexed triangles as a little-endian binary STL file."""
    path = Path(path)
    vertices = np.asarray(vertices_Nx3, dtype=np.float64)
    triangles = np.asarray(triangles_Mx3, dtype=np.int64)
    if vertices.ndim != 2 or vertices.shape[1] != 3:
        raise ValueError("vertices must have shape (N, 3)")
    if triangles.size == 0:
        triangles = np.empty((0, 3), dtype=np.int64)
    if triangles.ndim != 2 or triangles.shape[1] != 3:
        raise ValueError("triangles must have shape (M, 3)")
    if not np.isfinite(vertices).all():
        raise ValueError("vertices must be finite")
    if triangles.size and (triangles.min() < 0 or triangles.max() >= len(vertices)):
        raise ValueError("triangle index is outside the vertex array")
    if len(triangles) > 0xFFFFFFFF:
        raise ValueError("binary STL supports at most 2^32-1 triangles")

    faces = vertices[triangles]
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    good = lengths > np.finfo(np.float64).eps
    normals[good] /= lengths[good, None]
    normals[~good] = 0.0

    records = np.zeros(len(triangles), dtype=np.dtype([
        ("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")
    ]))
    records["normal"] = normals
    records["vertices"] = faces
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.{uuid.uuid4().hex[:8]}.tmp")
    with tmp.open("wb") as stream:
        stream.write(b"hivecore-navigation scene3d".ljust(80, b"\0"))
        stream.write(struct.pack("<I", len(triangles)))
        stream.write(records.tobytes())
    tmp.replace(path)


@dataclass(frozen=True)
class StaticMapAsset:
    revision_key: str
    floor_stl_path: Path | None
    wall_stl_path: Path | None
    floor_triangles: int
    wall_triangles: int
    ground_z: float
    ground_plane: tuple[float, float, float] | None = None


@dataclass(frozen=True)
class _Grid:
    data: np.ndarray
    x0: float
    y0: float
    resolution: float


def _grid(value: Any) -> _Grid | None:
    if value is None:
        return None
    if isinstance(value, (tuple, list)) and len(value) >= 4:
        data, x0, y0, resolution = value[:4]
    elif hasattr(value, "info") and hasattr(value, "data"):
        info = value.info
        width, height = int(info.width), int(info.height)
        data = np.asarray(value.data).reshape(height, width)
        resolution = info.resolution
        origin = info.origin.position
        x0, y0 = origin.x, origin.y
    else:
        data, x0, y0, resolution = value, 0.0, 0.0, 1.0
    data = np.asarray(data)
    if data.ndim != 2 or data.size == 0:
        return None
    resolution = float(resolution)
    if not np.isfinite(resolution) or resolution <= 0:
        raise ValueError("grid resolution must be positive")
    return _Grid(data, float(x0), float(y0), resolution)


def _masks(grid: _Grid) -> tuple[np.ndarray, np.ndarray]:
    data = grid.data
    if data.dtype == np.uint8:
        return data >= 250, data <= 80
    return data == 0, data >= 65


def _rectangles(mask: np.ndarray, stop_after: int | None = None) -> list[tuple[int, int, int, int]]:
    """Greedily partition true cells into maximal axis-aligned rectangles."""
    remaining = np.asarray(mask, dtype=bool).copy()
    result: list[tuple[int, int, int, int]] = []
    height, width = remaining.shape
    while remaining.any():
        row, col = np.argwhere(remaining)[0]
        col_end = col
        while col_end < width and remaining[row, col_end]:
            col_end += 1
        row_end = row + 1
        while row_end < height and remaining[row_end, col:col_end].all():
            row_end += 1
        remaining[row:row_end, col:col_end] = False
        result.append((int(row), int(row_end), int(col), int(col_end)))
        if stop_after is not None and len(result) >= stop_after:
            break
    return result


def _plane(value: Any, ground_z: float) -> tuple[float, float, float]:
    if value is None:
        return 0.0, 0.0, float(ground_z)
    plane = tuple(float(component) for component in value)
    if len(plane) != 3 or not np.isfinite(plane).all():
        raise ValueError("ground_plane must contain three finite coefficients")
    return plane


def _ground_height(plane: tuple[float, float, float], x: float, y: float) -> float:
    return plane[0] * x + plane[1] * y + plane[2]


def _floor_geometry(rects: list[tuple[int, int, int, int]], grid: _Grid,
                    plane: tuple[float, float, float]):
    vertices, triangles = [], []
    for r0, r1, c0, c1 in rects:
        x0, x1 = grid.x0 + c0 * grid.resolution, grid.x0 + c1 * grid.resolution
        y0, y1 = grid.y0 + r0 * grid.resolution, grid.y0 + r1 * grid.resolution
        base = len(vertices)
        vertices.extend(((x0, y0, _ground_height(plane, x0, y0)),
                         (x1, y0, _ground_height(plane, x1, y0)),
                         (x1, y1, _ground_height(plane, x1, y1)),
                         (x0, y1, _ground_height(plane, x0, y1))))
        triangles.extend(((base, base + 1, base + 2), (base, base + 2, base + 3)))
    return np.asarray(vertices, float).reshape(-1, 3), np.asarray(triangles, np.int64).reshape(-1, 3)


def _runs(mask: np.ndarray):
    """Yield half-open true runs as (fixed_index, start, end)."""
    padded = np.pad(np.asarray(mask, dtype=np.int8), ((0, 0), (1, 1)))
    transitions = np.diff(padded, axis=1)
    starts = np.argwhere(transitions == 1)
    ends = np.argwhere(transitions == -1)
    for (fixed, start), (end_fixed, end) in zip(starts, ends):
        if fixed != end_fixed:  # pragma: no cover - binary run invariant
            raise RuntimeError("unbalanced boundary run")
        yield int(fixed), int(start), int(end)


def _wall_geometry(mask: np.ndarray, rects, grid: _Grid,
                   plane: tuple[float, float, float], default_h: float):
    """Build one continuous top cap plus merged outer-perimeter wall quads."""
    vertices, triangles = [], []

    def quad(points):
        base = len(vertices)
        vertices.extend(points)
        triangles.extend(((base, base + 1, base + 2),
                          (base, base + 2, base + 3)))

    # A merged top cap has no internal faces, seams or coplanar overlap.
    for r0, r1, c0, c1 in rects:
        x0, x1 = grid.x0 + c0 * grid.resolution, grid.x0 + c1 * grid.resolution
        y0, y1 = grid.y0 + r0 * grid.resolution, grid.y0 + r1 * grid.resolution
        quad(((x0, y0, _ground_height(plane, x0, y0) + default_h),
              (x1, y0, _ground_height(plane, x1, y0) + default_h),
              (x1, y1, _ground_height(plane, x1, y1) + default_h),
              (x0, y1, _ground_height(plane, x0, y1) + default_h)))

    # Boundary masks are merged into maximal collinear runs. A ten-metre wall
    # therefore contributes one smooth vertical quad per exposed side.
    north = mask & ~np.pad(mask[:-1, :], ((1, 0), (0, 0)))
    south = mask & ~np.pad(mask[1:, :], ((0, 1), (0, 0)))
    west = mask & ~np.pad(mask[:, :-1], ((0, 0), (1, 0)))
    east = mask & ~np.pad(mask[:, 1:], ((0, 0), (0, 1)))
    for boundary, south_side in ((north, False), (south, True)):
        for row, c0, c1 in _runs(boundary):
            x0, x1 = grid.x0 + c0 * grid.resolution, grid.x0 + c1 * grid.resolution
            y = grid.y0 + (row + int(south_side)) * grid.resolution
            z0, z1 = _ground_height(plane, x0, y), _ground_height(plane, x1, y)
            if south_side:
                quad(((x1, y, z1), (x0, y, z0),
                      (x0, y, z0 + default_h), (x1, y, z1 + default_h)))
            else:
                quad(((x0, y, z0), (x1, y, z1),
                      (x1, y, z1 + default_h), (x0, y, z0 + default_h)))
    for boundary, east_side in ((west, False), (east, True)):
        for col, r0, r1 in _runs(boundary.T):
            y0, y1 = grid.y0 + r0 * grid.resolution, grid.y0 + r1 * grid.resolution
            x = grid.x0 + (col + int(east_side)) * grid.resolution
            z0, z1 = _ground_height(plane, x, y0), _ground_height(plane, x, y1)
            if east_side:
                quad(((x, y0, z0), (x, y1, z1),
                      (x, y1, z1 + default_h), (x, y0, z0 + default_h)))
            else:
                quad(((x, y1, z1), (x, y0, z0),
                      (x, y0, z0 + default_h), (x, y1, z1 + default_h)))
    return np.asarray(vertices, float).reshape(-1, 3), np.asarray(triangles, np.int64).reshape(-1, 3)


def _continuous_floor(mask: np.ndarray) -> np.ndarray:
    """Close one-cell cracks and fill enclosed holes for a seamless floor."""
    closed = binary_closing(
        np.asarray(mask, dtype=bool), structure=np.ones((3, 3), bool),
        border_value=1,
    )
    return binary_fill_holes(closed)


def _remove_wall_specks(mask: np.ndarray) -> np.ndarray:
    """Drop isolated returns when the map also contains supported obstacles."""
    mask = np.asarray(mask, dtype=bool)
    components, count = label(mask, structure=np.ones((3, 3), np.int8))
    if count == 0:
        return mask
    sizes = np.bincount(components.ravel())
    supported = sizes >= 2
    supported[0] = False
    # Preserve a synthetic/tiny input whose only evidence is one cell.
    return supported[components] if supported.any() else mask


def _disk(radius: int) -> np.ndarray:
    yy, xx = np.ogrid[-radius:radius + 1, -radius:radius + 1]
    return xx * xx + yy * yy <= radius * radius


def _connected_ground(floor: np.ndarray, walls: np.ndarray, radius: int = 3) -> np.ndarray:
    """Join scan-spaced floor returns, but only near observed ground support."""
    structure = _disk(radius)
    support = binary_dilation(floor, structure=structure)
    candidate = binary_fill_holes(binary_closing(floor, structure=structure))
    candidate &= support & ~walls
    components, count = label(candidate)
    if count == 0:
        return floor & ~walls
    sizes = np.bincount(components.ravel())
    sizes[0] = 0
    return (components == int(sizes.argmax())) & ~walls


def _cloud_grid(points: Any, plane: tuple[float, float, float], ground_clearance: float,
                ceiling_clearance: float, resolution: float = 0.10):
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] < 3:
        return None
    points = points[np.isfinite(points[:, :3]).all(axis=1)]
    if not len(points):
        return None
    lo, hi = points[:, :2].min(axis=0) - resolution * 0.5, points[:, :2].max(axis=0) + resolution * 0.5
    while np.prod(np.maximum(1, np.ceil((hi - lo) / resolution).astype(int))) > 2_000_000:
        resolution *= 2.0
    width, height = np.maximum(1, np.ceil((hi - lo) / resolution).astype(int))
    ix = np.clip(np.floor((points[:, 0] - lo[0]) / resolution).astype(int), 0, width - 1)
    iy = np.clip(np.floor((points[:, 1] - lo[1]) / resolution).astype(int), 0, height - 1)
    floor = np.zeros((height, width), bool)
    wall = np.zeros_like(floor)
    heights = np.zeros((height, width), np.float32)
    ground = plane[0] * points[:, 0] + plane[1] * points[:, 1] + plane[2]
    dz = points[:, 2] - ground
    floor_sel = (dz >= -.15) & (dz <= ground_clearance)
    wall_sel = (dz > ground_clearance) & (dz <= ceiling_clearance)
    floor[iy[floor_sel], ix[floor_sel]] = True
    wall[iy[wall_sel], ix[wall_sel]] = True
    np.maximum.at(heights, (iy[wall_sel], ix[wall_sel]), dz[wall_sel])
    floor = _connected_ground(floor, wall)
    return _Grid(np.zeros_like(floor, np.int8), float(lo[0]), float(lo[1]), resolution), floor, wall, heights


def _coarsen(mask: np.ndarray, heights: np.ndarray | None):
    h, w = mask.shape
    ph, pw = h % 2, w % 2
    padded = np.pad(mask, ((0, ph), (0, pw)), constant_values=False)
    blocks = padded.reshape((padded.shape[0] // 2, 2, padded.shape[1] // 2, 2))
    # Majority coverage preserves one-cell-wide wall runs without turning every
    # isolated return into an occupied 2x2 block (the old ``any`` inflation).
    coarse = blocks.sum(axis=(1, 3)) >= 2
    if heights is None:
        return coarse, None
    hp = np.pad(heights, ((0, ph), (0, pw)), constant_values=0)
    return coarse, hp.reshape((hp.shape[0] // 2, 2, hp.shape[1] // 2, 2)).max(axis=(1, 3))


def _display_mask(grid: _Grid, mask: np.ndarray, display_resolution: float,
                  support: float) -> tuple[_Grid, np.ndarray]:
    """Pool a fine grid into display cells using coverage, never ``any``.

    The variable source-cell count at non-integral scale ratios is handled by
    an integral image.  Edge blocks use their real (unpadded) area so map
    borders are not accidentally discarded.
    """
    if grid.resolution >= display_resolution - 1e-12:
        return grid, np.asarray(mask, dtype=bool)
    height, width = mask.shape
    ratio = display_resolution / grid.resolution
    factor = int(round(ratio))
    if factor >= 2 and abs(ratio - factor) <= 1e-9:
        pad_h, pad_w = (-height) % factor, (-width) % factor
        padded = np.pad(mask, ((0, pad_h), (0, pad_w)), constant_values=False)
        counts = padded.reshape(
            padded.shape[0] // factor, factor, padded.shape[1] // factor, factor).sum(axis=(1, 3))
        row_sizes = np.minimum(factor, height - np.arange(counts.shape[0]) * factor)
        col_sizes = np.minimum(factor, width - np.arange(counts.shape[1]) * factor)
        pooled = counts >= support * (row_sizes[:, None] * col_sizes[None, :])
        return _Grid(np.zeros_like(pooled, np.int8), grid.x0, grid.y0,
                     factor * grid.resolution), pooled
    coarse_w = max(1, int(np.ceil(width * grid.resolution / display_resolution)))
    coarse_h = max(1, int(np.ceil(height * grid.resolution / display_resolution)))
    x_edges = np.minimum(
        width, np.floor(np.arange(coarse_w + 1) * display_resolution / grid.resolution + 1e-9).astype(int))
    y_edges = np.minimum(
        height, np.floor(np.arange(coarse_h + 1) * display_resolution / grid.resolution + 1e-9).astype(int))
    x_edges[-1], y_edges[-1] = width, height
    # A target cell is always wider than a source cell here, but guard against
    # floating-point edge duplication for unusual resolutions.
    x_edges = np.maximum.accumulate(x_edges)
    y_edges = np.maximum.accumulate(y_edges)
    summed = np.pad(np.asarray(mask, dtype=np.int32).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    counts = (summed[y_edges[1:, None], x_edges[None, 1:]]
              - summed[y_edges[:-1, None], x_edges[None, 1:]]
              - summed[y_edges[1:, None], x_edges[None, :-1]]
              + summed[y_edges[:-1, None], x_edges[None, :-1]])
    areas = np.diff(y_edges)[:, None] * np.diff(x_edges)[None, :]
    pooled = (areas > 0) & (counts >= support * areas)
    return _Grid(np.zeros_like(pooled, np.int8), grid.x0, grid.y0, display_resolution), pooled


class StaticMapCompiler:
    def __init__(self, cache_dir: Path):
        self.cache_dir = Path(cache_dir)

    def _cached(self, revision_key: str, digest: str) -> StaticMapAsset | None:
        manifest = self.cache_dir / f"map_{digest}.json"
        try:
            raw = json.loads(manifest.read_text(encoding="utf-8"))
            if raw["revision_key"] != revision_key:
                return None
            floor = Path(raw["floor_stl_path"]) if raw["floor_stl_path"] else None
            wall = Path(raw["wall_stl_path"]) if raw["wall_stl_path"] else None
            if (floor is not None and not floor.is_file()) or (wall is not None and not wall.is_file()):
                return None
            plane = tuple(float(value) for value in raw["ground_plane"])
            if len(plane) != 3 or not np.isfinite(plane).all():
                return None
            return StaticMapAsset(revision_key, floor, wall, int(raw["floor_triangles"]),
                                  int(raw["wall_triangles"]), float(raw["ground_z"]), plane)
        except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError):
            return None

    def compile(self, revision_key: str, occ_grid=None, floor_grid=None, static_xyz=None,
                ground_z: float = 0.0, ground_clearance_m: float = 0.06,
                ceiling_clearance_m: float = 1.60, default_wall_h: float = 0.85,
                max_wall_boxes: int = 124, ground_plane=None,
                display_resolution: float = 0.20, wall_support: float = 0.20,
                floor_support: float = 0.30) -> StaticMapAsset:
        with _MAP_COMPILE_LOCK:
            return self._compile_locked(
                revision_key, occ_grid, floor_grid, static_xyz, ground_z,
                ground_clearance_m, ceiling_clearance_m, default_wall_h, max_wall_boxes,
                ground_plane, display_resolution, wall_support, floor_support,
            )

    def _compile_locked(self, revision_key: str, occ_grid=None, floor_grid=None, static_xyz=None,
                        ground_z: float = 0.0, ground_clearance_m: float = 0.06,
                        ceiling_clearance_m: float = 1.60, default_wall_h: float = 0.85,
                        max_wall_boxes: int = 124, ground_plane=None,
                        display_resolution: float = 0.20, wall_support: float = 0.20,
                        floor_support: float = 0.30) -> StaticMapAsset:
        digest = hashlib.sha256(f"architectural-25d-v3|{revision_key}".encode("utf-8")).hexdigest()[:24]
        cached = self._cached(str(revision_key), digest)
        if cached is not None:
            return cached
        if max_wall_boxes < 1:
            raise ValueError("max_wall_boxes must be positive")
        if not np.isfinite(display_resolution) or display_resolution <= 0:
            raise ValueError("display_resolution must be positive")
        if not 0 < wall_support <= 1 or not 0 < floor_support <= 1:
            raise ValueError("display support thresholds must be in (0, 1]")
        plane = _plane(ground_plane, ground_z)
        self.cache_dir.mkdir(parents=True, exist_ok=True)

        occ = _grid(occ_grid)
        floor_layer = _grid(floor_grid)
        floor_parts: list[tuple[_Grid, np.ndarray]] = []
        wall_source = None
        if occ is not None:
            free, occupied = _masks(occ)
            floor_parts.append(_display_mask(occ, free, display_resolution, floor_support))
            wall_grid, wall_mask = _display_mask(occ, occupied, display_resolution, wall_support)
            wall_source = (wall_grid, wall_mask, None)
        if floor_layer is not None:
            free, _ = _masks(floor_layer)
            floor_parts.append(_display_mask(floor_layer, free, display_resolution, floor_support))

        cloud = _cloud_grid(static_xyz, plane, float(ground_clearance_m),
                            float(ceiling_clearance_m)) if static_xyz is not None else None
        if cloud is not None:
            cloud_grid, cloud_floor, cloud_walls, cloud_heights = cloud
            if not floor_parts:
                floor_parts.append(_display_mask(
                    cloud_grid, cloud_floor, display_resolution, floor_support))
            if wall_source is None:
                wall_grid, wall_mask = _display_mask(
                    cloud_grid, cloud_walls, display_resolution, wall_support)
                # Tactical obstacles deliberately have one clean height; raw
                # per-cell cloud maxima caused noisy skylines and occlusion.
                wall_source = (wall_grid, wall_mask, None)

        floor_vertices, floor_triangles, vertex_offset = [], [], 0
        for source, mask in floor_parts:
            mask = _continuous_floor(mask)
            vertices, triangles = _floor_geometry(_rectangles(mask), source, plane)
            floor_vertices.append(vertices)
            floor_triangles.append(triangles + vertex_offset)
            vertex_offset += len(vertices)
        fv = np.vstack(floor_vertices) if floor_vertices else np.empty((0, 3))
        ft = np.vstack(floor_triangles) if floor_triangles else np.empty((0, 3), np.int64)

        wv, wt = np.empty((0, 3)), np.empty((0, 3), np.int64)
        if wall_source is not None:
            source, mask, heights = wall_source
            mask = _remove_wall_specks(mask)
            rects = _rectangles(mask, max_wall_boxes + 1)
            while len(rects) > max_wall_boxes and (mask.shape[0] > 1 or mask.shape[1] > 1):
                mask, heights = _coarsen(mask, heights)
                source = _Grid(source.data, source.x0, source.y0, source.resolution * 2.0)
                rects = _rectangles(mask, max_wall_boxes + 1)
            wv, wt = _wall_geometry(mask, rects, source, plane, float(default_wall_h))

        floor_path = self.cache_dir / f"floor_{digest}.stl" if len(ft) else None
        wall_path = self.cache_dir / f"walls_{digest}.stl" if len(wt) else None
        if floor_path is not None:
            write_binary_stl(floor_path, fv, ft)
        if wall_path is not None:
            write_binary_stl(wall_path, wv, wt)
        asset = StaticMapAsset(
            str(revision_key), floor_path, wall_path, len(ft), len(wt), float(ground_z), plane)
        raw = asdict(asset)
        raw["floor_stl_path"] = str(floor_path) if floor_path else None
        raw["wall_stl_path"] = str(wall_path) if wall_path else None
        manifest = self.cache_dir / f"map_{digest}.json"
        tmp = manifest.with_name(f".{manifest.name}.{os.getpid()}.{uuid.uuid4().hex[:8]}.tmp")
        tmp.write_text(json.dumps(raw, sort_keys=True), encoding="utf-8")
        tmp.replace(manifest)
        return asset
