#!/usr/bin/env python3
"""Offline PCD cleaner for indoor SLAM maps.

Removes:
1. Glass/mirror multi-bounce reflections far below floor or above ceiling.
2. Window-edge flying pixels and stray reflections (Statistical Outlier Removal).
3. Sparse dynamic-object trails / walking-person ghosts (Radius Outlier Removal).
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile

import numpy as np
import open3d as o3d


def clean_pcd_points(
    pts: np.ndarray,
    *,
    voxel_m: float = 0.05,
    sor_neighbors: int = 20,
    sor_std_ratio: float = 2.0,
    ror_radius: float = 0.35,
    ror_min_points: int = 6,
    min_z_offset: float = -0.8,
    max_z_offset: float = 4.5,
) -> tuple[np.ndarray, dict]:
    arr = np.asarray(pts, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] < 3 or len(arr) == 0:
        return np.zeros((0, 3), dtype=np.float64), {"input_points": 0, "output_points": 0}
    arr = arr[:, :3]
    finite = np.all(np.isfinite(arr), axis=1)
    arr = arr[finite]
    n_in = int(len(arr))
    if n_in < 50:
        return arr, {"input_points": n_in, "output_points": n_in}

    # 1. Height sanity clip relative to robust floor estimate (drops glass mirror ghosts).
    floor_z = float(np.percentile(arr[:, 2], 5))
    keep_z = (arr[:, 2] >= floor_z + min_z_offset) & (arr[:, 2] <= floor_z + max_z_offset)
    arr = arr[keep_z]
    n_clip = int(len(arr))
    if n_clip < 50:
        return arr, {"input_points": n_in, "after_height_clip": n_clip, "output_points": n_clip}

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(arr)

    # 2. Equalize density so stationary-wait spots do not bias outlier thresholds.
    if voxel_m > 0.0:
        pcd = pcd.voxel_down_sample(float(voxel_m))
    n_vox = int(len(pcd.points))

    # 3. Statistical Outlier Removal (window-edge flying pixels / stray reflections).
    if sor_neighbors > 1 and n_vox > sor_neighbors:
        pcd, _ = pcd.remove_statistical_outlier(
            nb_neighbors=int(sor_neighbors), std_ratio=float(sor_std_ratio))
    n_sor = int(len(pcd.points))

    # 4. Radius Outlier Removal (sparse walking-person trails / floating ghosts).
    if ror_min_points > 1 and ror_radius > 0.0 and n_sor > ror_min_points:
        pcd, _ = pcd.remove_radius_outlier(
            nb_points=int(ror_min_points), radius=float(ror_radius))
    n_ror = int(len(pcd.points))

    out = np.asarray(pcd.points, dtype=np.float64)
    stats = {
        "input_points": n_in,
        "after_height_clip": n_clip,
        "after_voxel": n_vox,
        "after_sor": n_sor,
        "output_points": n_ror,
        "removed_ratio": round(1.0 - (n_ror / max(1, n_vox)), 4),
    }
    return out, stats


def clean_pcd_file(
    pcd_path: str | Path,
    *,
    output_path: str | Path | None = None,
    backup_raw: bool = True,
    voxel_m: float = 0.05,
    sor_neighbors: int = 20,
    sor_std_ratio: float = 2.0,
    ror_radius: float = 0.35,
    ror_min_points: int = 6,
) -> dict:
    src = Path(pcd_path)
    dst = Path(output_path) if output_path is not None else src
    pcd = o3d.io.read_point_cloud(str(src))
    pts = np.asarray(pcd.points, dtype=np.float64)
    cleaned, stats = clean_pcd_points(
        pts,
        voxel_m=voxel_m,
        sor_neighbors=sor_neighbors,
        sor_std_ratio=sor_std_ratio,
        ror_radius=ror_radius,
        ror_min_points=ror_min_points,
    )
    if len(cleaned) < 50:
        raise ValueError(f"cleaned PCD has too few points ({len(cleaned)}) from {src}")
    out_pcd = o3d.geometry.PointCloud()
    out_pcd.points = o3d.utility.Vector3dVector(cleaned)
    dst.parent.mkdir(parents=True, exist_ok=True)
    if backup_raw and src.resolve() == dst.resolve():
        raw = src.with_suffix(".raw.pcd")
        if not raw.exists():
            # Publish a complete, independent copy without replacing a racing backup.
            with tempfile.NamedTemporaryFile(dir=src.parent) as backup:
                with src.open("rb") as stream:
                    shutil.copyfileobj(stream, backup)
                backup.flush()
                try:
                    os.link(backup.name, raw)
                except FileExistsError:
                    pass
    tmp = dst.with_suffix(dst.suffix + f".{os.getpid()}.tmp.pcd")
    if not o3d.io.write_point_cloud(str(tmp), out_pcd, write_ascii=False):
        raise OSError(f"failed to write cleaned PCD to {tmp}")
    os.replace(tmp, dst)
    stats["pcd"] = str(dst)
    return stats


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Clean dynamic ghosts and window/flying-pixel noise from a saved PCD.")
    ap.add_argument("--pcd", required=True, help="Input PCD path")
    ap.add_argument("--out", default=None, help="Output PCD path (default: overwrite input atomically)")
    ap.add_argument("--backup-raw", action=argparse.BooleanOptionalAction, default=True,
                    help="Keep the first original as <stem>.raw.pcd for in-place cleaning")
    ap.add_argument("--voxel", type=float, default=0.05, help="Voxel size in metres (default 0.05, use 0 to skip downsampling)")
    ap.add_argument("--sor-neighbors", type=int, default=20)
    ap.add_argument("--sor-std", type=float, default=2.0)
    ap.add_argument("--ror-radius", type=float, default=0.35)
    ap.add_argument("--ror-min-points", type=int, default=6)
    args = ap.parse_args(argv)
    stats = clean_pcd_file(
        args.pcd,
        output_path=args.out,
        backup_raw=args.backup_raw,
        voxel_m=args.voxel,
        sor_neighbors=args.sor_neighbors,
        sor_std_ratio=args.sor_std,
        ror_radius=args.ror_radius,
        ror_min_points=args.ror_min_points,
    )
    print(json.dumps(stats, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
