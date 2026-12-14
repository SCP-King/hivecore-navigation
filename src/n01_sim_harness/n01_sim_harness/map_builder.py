"""Build a synthetic offline map. Rectangles use [xmin, ymin, xmax, ymax].

Rooms, corridors, and solids also accept objects with bounds_xy.
Racks and pillars additionally accept their architectural forms.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .curved_geometry import occupied_wall_segments, rasterize_curved_corridors


@dataclass(frozen=True)
class MapFiles:
    pcd: Path
    pgm: Path
    meta: Path


def _rectangle(value, label):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError(f"{label} must be [xmin, ymin, xmax, ymax]")
    xmin, ymin, xmax, ymax = map(float, value)
    if not (all(map(math.isfinite, (xmin, ymin, xmax, ymax))) and xmin < xmax and ymin < ymax):
        raise ValueError(f"invalid rectangle in {label}")
    return xmin, ymin, xmax, ymax


def _geometry_entry(entry: Any, group: str) -> dict[str, Any]:
    box = dict(entry) if isinstance(entry, dict) else {"bounds_xy": entry}
    if "bounds_xy" not in box and group == "racks":
        box["bounds_xy"] = [box[key] for key in ("x_min", "y_min", "x_max", "y_max")]
    if "bounds_xy" not in box and group == "pillars":
        x, y, size = (float(box[key]) for key in ("x", "y", "size_m"))
        half = size / 2
        box["bounds_xy"] = [x - half, y - half, x + half, y + half]
    return box


def ground_coefficients(metadata):
    """Return z = ax + by + c from legacy or Cartesian plane metadata."""
    plane = tuple(map(float, metadata.get("ground_plane", [0.0, 0.0, 0.0])))
    if len(plane) == 4 and plane[2] != 0:
        plane = (-plane[0] / plane[2], -plane[1] / plane[2], -plane[3] / plane[2])
    if len(plane) != 3 or not all(map(math.isfinite, plane)):
        raise ValueError("invalid ground_plane")
    return plane


def _write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _write_pcd(path, grid, heights, x, y, ground, resolution):
    iy, ix = np.nonzero(grid == 254)
    floor = np.column_stack((x[ix], y[iy], np.full(len(ix), ground))).astype("<f4")
    count = len(floor)
    columns = []
    # Compare occupied heights against all eight neighbors, with the map
    # exterior and non-obstacle cells treated as zero height.
    obstacle_heights = np.where(grid == 0, heights, 0.0)
    padded = np.pad(obstacle_heights, 1)
    rows, cols = heights.shape
    surface = np.zeros(heights.shape, dtype=bool)
    for dy in range(3):
        for dx in range(3):
            if (dy, dx) != (1, 1):
                surface |= obstacle_heights > padded[dy:dy + rows, dx:dx + cols]
    surface &= obstacle_heights > 0

    spacing = max(resolution, 0.10)
    for height in np.unique(obstacle_heights[surface]):
        iy, ix = np.nonzero(surface & (obstacle_heights == height))
        z = ground + np.linspace(0, height, math.ceil(height / spacing) + 1)[1:]
        columns.append((ix, iy, z))
        count += len(ix) * len(z)
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA binary\n"
    )
    digest = hashlib.sha256()
    with path.open("wb") as stream:
        for payload in (header.encode("ascii"), memoryview(floor).cast("B")):
            stream.write(payload)
            digest.update(payload)
        for ix, iy, z in columns:
            for level in z:
                points = np.column_stack((x[ix], y[iy], np.full(len(ix), level))).astype("<f4")
                payload = memoryview(points).cast("B")
                stream.write(payload)
                digest.update(payload)
    return digest.hexdigest(), len(floor), floor[len(floor) // 2, :2].tolist()


def build_map(
    spec_path: str | Path, output_dir: str | Path, name: str | None = None,
) -> MapFiles:
    """Build the occupancy, PCD, and architecture files."""
    spec_path = Path(spec_path)
    spec = json.loads(spec_path.read_text(encoding="utf-8"))
    name = name if name is not None else spec.get("name", spec_path.stem)
    if not isinstance(name, str) or not name or Path(name).name != name or name in (".", ".."):
        raise ValueError("map name must be a single filename stem")
    bounds = _rectangle(spec["bounds_xy"], "bounds_xy")
    xmin, ymin, xmax, ymax = bounds
    resolution = float(spec["resolution_m"])
    ground = float(spec["ground_z_m"])
    wall_height = float(spec["wall_height_m"])
    if not (0.01 <= resolution <= 0.5 and math.isfinite(ground)
            and math.isfinite(wall_height) and wall_height > 0):
        raise ValueError("invalid resolution_m (expected 0.01–0.5), ground_z_m or wall_height_m")

    def cell_count(span):
        cells = span / resolution
        return math.ceil(cells - 1e-9) if cells > 1e-9 else 1

    width, height = cell_count(xmax - xmin), cell_count(ymax - ymin)
    x = xmin + (np.arange(width) + 0.5) * resolution
    y = ymin + (np.arange(height) + 0.5) * resolution
    grid = np.full((height, width), 205, dtype=np.uint8)
    heights = np.zeros(grid.shape)
    def rectangles(group):
        for entry in spec.get(group, []):
            box = _geometry_entry(entry, group)
            x0, y0, x1, y1 = _rectangle(box["bounds_xy"], group)
            if not (xmin <= x0 < x1 <= xmax and ymin <= y0 < y1 <= ymax):
                raise ValueError(f"{group} rectangle falls outside bounds_xy")
            yield box, (x0, y0, x1, y1)

    for group in ("rooms", "corridors"):
        for _, (x0, y0, x1, y1) in rectangles(group):
            grid[np.ix_((y >= y0) & (y < y1), (x >= x0) & (x < x1))] = 254

    curved_corridors = spec.get("curved_corridors")
    if curved_corridors:
        curved_walls, curved_lanes = rasterize_curved_corridors(
            curved_corridors, grid, heights, x, y, wall_height, filter_walls=False)

    solids = {group: [] for group in ("walls", "boxes", "pillars", "racks")}
    for group, entries in solids.items():
        for box, (x0, y0, x1, y1) in rectangles(group):
            # Include overlapping cells so thin obstacles survive rasterization.
            epsilon = resolution * 1e-8
            xs = (x + resolution / 2 > x0 + epsilon) & (x - resolution / 2 < x1 - epsilon)
            ys = (y + resolution / 2 > y0 + epsilon) & (y - resolution / 2 < y1 - epsilon)
            mask = np.ix_(ys, xs)
            box_height = float(box.get("height_m", wall_height))
            if not math.isfinite(box_height) or box_height <= 0:
                raise ValueError(f"invalid height_m in {group}")
            entries.append(dict(box, bounds_xy=[x0, y0, x1, y1], height_m=box_height))
            grid[mask] = 0
            heights[mask] = np.maximum(heights[mask], box_height)
    if not np.any(grid == 254):
        raise ValueError("map requires at least one free cell after rasterization")

    directory = Path(output_dir).resolve()
    directory.mkdir(parents=True, exist_ok=True)
    files = MapFiles(directory / f"{name}.pcd", directory / f"{name}.pgm", directory / f"{name}.json")
    Image.fromarray(np.flipud(grid)).save(files.pgm)
    digest, support, reference_xy = _write_pcd(files.pcd, grid, heights, x, y, ground, resolution)
    scene_path = directory / f"{name}_scene_3d.json"
    scene = {
        "bounds_xy": bounds, "floor_z": ground, "wall_height_m": wall_height,
        **solids, "lanes": spec.get("lanes", []), "zones": spec.get("zones", []),
    }
    if curved_corridors:
        scene["curved_walls"] = occupied_wall_segments(curved_walls, grid, x, y)
        scene["lanes"] = [*scene["lanes"], *curved_lanes]
    _write_json(scene_path, scene)
    # The real exporter declares thresholds in its companion map-server YAML.
    _write_json(files.meta, {
        "schema": "n01.occupancy_grid.v1", "pcd": str(files.pcd), "pgm": str(files.pgm),
        "scene_3d_path": str(scene_path),
        "origin": [xmin, ymin, 0.0], "resolution_m": resolution, "size_px": [width, height],
        "width": width, "height": height, "ground_plane": [0, 0, 1, -ground],
        "occupied_thresh": 0.65, "free_thresh": 0.196, "boundary_is_obstacle": True,
        "occupied_cells": int(np.count_nonzero(grid == 0)), "free_cells": support,
    })
    _write_json(files.pcd.with_suffix(".pcd.n01.json"), {
        "schema": "n01.map_metadata.v1", "map_frame": "map", "slam_tracking_frame": "lidar_link",
        "body_frame": "base_link", "ground_reference": "dynamic_plane_projection",
        "ground": {"a": 0.0, "b": 0.0, "c": ground, "residual": 0.0, "support": support,
                   "reference_xy": reference_xy, "map_sha256": digest},
    })
    return files


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("spec", type=Path)
    parser.add_argument("--output-dir", default=".", type=Path)
    parser.add_argument("--name", help="Override the output filename stem")
    args = parser.parse_args(argv)
    try:
        files = build_map(args.spec, args.output_dir, args.name)
    except (OSError, TypeError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    print(files.meta)
    return 0
