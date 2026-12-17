#!/usr/bin/env python3
"""Export a PCD to a strictly enclosed map_server occupancy grid + preview PNG.

Requires the ground plane recorded for that PCD in
config/n01_map_ground_profiles.json (or --ground-z/--ground-a/--ground-b).

When measured ground points exist in the PCD (normal real-robot scans), free
space is constrained to the ground-supported 4-connected interior component
containing the map origin (sealing minor wall pinholes and discarding stray
outside-glass reflections), and every open doorway/corridor end is sealed by a
1-cell boundary obstacle so the resulting traversable region is strictly closed
inside the walls.  Falls back to convex-hull reachability only if a synthetic
PCD has no ground points.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import (binary_closing, binary_dilation, binary_fill_holes,
                           distance_transform_edt, gaussian_filter, label,
                           map_coordinates)
from scipy.spatial import cKDTree
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'n01_static_map'))
from n01_static_map.pcd_xyz import parse_pcd_xyz


def load_ground(pcd: Path, args):
    if args.ground_z is not None:
        return float(args.ground_a), float(args.ground_b), float(args.ground_z)
    profiles = json.loads((ROOT / 'config' / 'n01_map_ground_profiles.json').read_text())
    entry = profiles.get('maps', {}).get(str(pcd))
    if not entry:
        raise SystemExit(f'no ground profile for {pcd}; pass --ground-z')
    return float(entry['a']), float(entry['b']), float(entry['c'])


def _disk(radius_cells: int) -> np.ndarray:
    r = max(1, int(radius_cells))
    yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
    return (xx * xx + yy * yy) <= (r * r)


def _rasterize_xy(x, y, x0, y0, w, h, res):
    grid = np.zeros((h, w), dtype=bool)
    if not len(x):
        return grid
    ix = np.floor((x - x0) / res).astype(np.int64)
    iy = np.floor((y - y0) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    grid[iy[ok], ix[ok]] = True
    return grid


def _smooth_local_ground(xs, ys, plane_residual, cell_m=1.0, smooth_m=1.5):
    """Estimate map bow/drift as a robust, smooth correction to a seed plane.

    The saved plane is intentionally a local navigation estimate.  Accumulated
    SLAM maps can bend slowly outside that fit radius, so equal-area cell
    medians (rather than point-density-weighted least squares) estimate the
    floor residual field.  A neighbour consistency check rejects isolated low
    obstacles before normalized Gaussian smoothing.
    """
    candidate = (plane_residual >= -.10) & (plane_residual <= .15)
    if np.count_nonzero(candidate) < 40:
        return np.zeros_like(plane_residual), {
            'method': 'global_plane_only', 'support_cells': 0,
        }
    x, y, residual = xs[candidate], ys[candidate], plane_residual[candidate]
    x0 = math.floor(float(x.min()) / cell_m) * cell_m
    y0 = math.floor(float(y.min()) / cell_m) * cell_m
    width = int(math.floor((float(x.max()) - x0) / cell_m)) + 1
    height = int(math.floor((float(y.max()) - y0) / cell_m)) + 1
    ix = np.clip(np.floor((x - x0) / cell_m).astype(np.int64), 0, width - 1)
    iy = np.clip(np.floor((y - y0) / cell_m).astype(np.int64), 0, height - 1)
    flat = iy * width + ix
    order = np.argsort(flat)
    keys, starts, counts = np.unique(flat[order], return_index=True, return_counts=True)
    enough = counts >= 4
    keys, starts, counts = keys[enough], starts[enough], counts[enough]

    def lower_surface(start, count):
        samples = residual[order[start:start + count]]
        quantile = np.percentile(samples, 25)
        seed = samples[np.argmin(np.abs(samples - quantile))]
        surface = samples[np.abs(samples - seed) <= .03]
        return np.median(surface)

    medians = np.asarray([
        lower_surface(start, count) for start, count in zip(starts, counts)
    ])
    sy, sx = np.divmod(keys, width)
    if len(medians) < 12:
        return np.zeros_like(plane_residual), {
            'method': 'global_plane_only', 'support_cells': int(len(medians)),
        }

    sample_xy = np.column_stack((sx, sy)).astype(float)
    neighbours = min(9, len(medians))
    _, near = cKDTree(sample_xy).query(sample_xy, k=neighbours)
    local_median = np.median(medians[np.atleast_2d(near)], axis=1)
    keep = np.abs(medians - local_median) <= .05
    sx, sy, medians = sx[keep], sy[keep], medians[keep]

    values = np.zeros((height, width), dtype=float)
    weights = np.zeros_like(values)
    values[sy, sx] = medians
    weights[sy, sx] = 1.0
    sigma = max(.5, smooth_m / cell_m)
    numerator = gaussian_filter(values, sigma=sigma, mode='constant')
    denominator = gaussian_filter(weights, sigma=sigma, mode='constant')
    correction_grid = np.divide(numerator, denominator,
                                out=np.zeros_like(numerator), where=denominator > 1e-8)
    support_distance = distance_transform_edt(weights == 0) * cell_m
    correction_grid[support_distance > 4.0] = 0.0
    # Grid values live at cell centres.  Clamp interpolation within the
    # observed cell extent, but never extrapolate the correction beyond it.
    qx = np.clip((xs - x0) / cell_m - .5, 0, width - 1)
    qy = np.clip((ys - y0) / cell_m - .5, 0, height - 1)
    correction = map_coordinates(correction_grid, (qy, qx), order=1, mode='nearest')
    inside = ((xs >= x0) & (xs < x0 + width * cell_m)
              & (ys >= y0) & (ys < y0 + height * cell_m))
    correction[~inside] = 0.0
    before = plane_residual[candidate]
    after = before - correction[candidate]
    return correction, {
        'method': 'robust_equal_area_gaussian_residual_field',
        'cell_m': cell_m, 'smooth_m': smooth_m,
        'support_cells': int(len(medians)),
        'residual_cm_before_p5_p50_p95': (np.percentile(before, [5, 50, 95]) * 100).tolist(),
        'residual_cm_after_p5_p50_p95': (np.percentile(after, [5, 50, 95]) * 100).tolist(),
    }


def _supported_obstacle_points(x, y, z):
    """Require four other returns within 20 cm in 3D."""
    points = np.column_stack((x, y, z))
    # Query only the fifth nearest distance (including the point itself).
    distances, _ = cKDTree(points).query(points, k=[5], distance_upper_bound=.20 + 1e-12)
    return distances[:, 0] <= .20


def _rasterize_obstacles(x, y, x0, y0, w, h, res, *, stats=None):
    """Reject sparse 8-connected components before closing can join them."""
    counts = np.zeros((h, w), dtype=np.uint32)
    ix = np.floor((x - x0) / res).astype(np.int64)
    iy = np.floor((y - y0) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
    np.add.at(counts, (iy[ok], ix[ok]), 1)
    occupied = counts > 0
    components, _ = label(occupied, structure=np.ones((3, 3), dtype=bool))
    sizes = np.bincount(components.ravel())
    totals = np.bincount(components.ravel(), weights=counts.ravel())
    sparse = (sizes <= 2) & (totals < 4)
    sparse[0] = False
    unsupported = sparse[components]
    if stats is not None:
        stats['removed_single_cell_speckles'] = int(np.sum(sparse & (sizes == 1)))
        stats['removed_sparse_cell_points'] = int(totals[sparse].sum())
    return occupied & ~unsupported, int(unsupported.sum())


GROUND_GAP_M = 1.05
WALL_MARGIN_M = 0.45


def _select_seed_component(free_mask, x0, y0, res, search_radius_m=1.0):
    labels, n_comp = label(free_mask)  # 4-connected
    if n_comp == 0:
        return None
    h, w = free_mask.shape
    orow = int(round((0.0 - y0) / res))
    ocol = int(round((0.0 - x0) / res))
    seed = int(labels[orow, ocol]) if (0 <= orow < h and 0 <= ocol < w) else 0
    if seed == 0 and search_radius_m > 0:
        radius = math.ceil(search_radius_m / res)
        top, left = max(0, orow - radius), max(0, ocol - radius)
        bottom, right = min(h, orow + radius + 1), min(w, ocol + radius + 1)
        if top < bottom and left < right:
            rows, cols = np.nonzero(free_mask[top:bottom, left:right])
            if rows.size:
                rows += top
                cols += left
                distances = np.hypot(rows * res + y0, cols * res + x0)
                nearest = distances.argmin()
                if distances[nearest] <= search_radius_m:
                    seed = labels[rows[nearest], cols[nearest]]
    if seed == 0:
        counts = np.bincount(labels.ravel())
        counts[0] = 0
        seed = int(counts.argmax())
    return labels == seed


def _build_ground_supported_enclosure(occ, gnd, x0, y0, res, *,
                                      ground_gap_m=GROUND_GAP_M,
                                      wall_margin_m=WALL_MARGIN_M):
    """Return reachable floor, retained obstacles, boundary and unreachable floor."""
    # Seal only 1-cell wall pinholes (3x3) so sparse corridor noise never forms false pockets.
    occ_sealed = binary_closing(occ, structure=np.ones((3, 3), dtype=bool))
    # The Mid-360 shadow radius exceeds the default canvas padding.
    # Let dilation extend beyond the canvas so erosion preserves edge returns.
    gap = max(1, round(ground_gap_m / res))
    closed = binary_closing(np.pad(gnd, gap), structure=_disk(gap))
    gnd_support = binary_fill_holes(closed[gap:-gap, gap:-gap])
    free_cand = gnd_support & ~occ_sealed
    reachable = _select_seed_component(free_cand, x0, y0, res)
    if reachable is None:
        raise SystemExit('no reachable ground-supported component')
    near_indoor = binary_dilation(reachable, structure=_disk(round(wall_margin_m / res)))
    occ_kept = occ & near_indoor

    # Complete ALL interior holes inside the enclosed map region:
    # - Holes surrounded mostly (>=85%) by real purple walls are solid pillar/cabinet cores -> obstacle.
    # - Holes bordering reachable floor are indoor scan shadows/gaps -> reachable free space.
    interior_filled = binary_fill_holes(reachable | occ_kept)
    interior_holes = interior_filled & ~(reachable | occ_kept)
    hole_labels, n_holes = label(interior_holes)
    for hid in range(1, n_holes + 1):
        comp = (hole_labels == hid)
        border = binary_dilation(comp, iterations=1) & ~comp
        n_border = int(border.sum())
        n_wall = int((border & occ_kept).sum())
        if n_border > 0 and (n_wall / n_border) >= 0.85:
            occ_kept |= comp
        else:
            reachable |= comp

    enclosed = free_cand & ~reachable
    boundary = binary_dilation(reachable, iterations=1) & ~reachable & ~occ_kept
    return reachable, occ_kept, boundary, enclosed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pcd', required=True)
    ap.add_argument('--out-dir', default='/home/demo/lyy/slam_data/occupancy_grid_maps')
    ap.add_argument('--resolution', type=float, default=.05)
    ap.add_argument('--pad', type=float, default=.50)
    ap.add_argument('--ground-z', type=float)
    ap.add_argument('--ground-a', type=float, default=0.)
    ap.add_argument('--ground-b', type=float, default=0.)
    args = ap.parse_args()
    pcd = Path(args.pcd).resolve()
    if not pcd.is_file():
        raise SystemExit(f'PCD not found: {pcd}')
    if not (.02 <= args.resolution <= .20):
        raise SystemExit('resolution must be 0.02..0.20 m')
    a, b, c = load_ground(pcd, args)
    xs, ys, zs = parse_pcd_xyz(str(pcd))
    ground = a * xs + b * ys + c
    global_dz = zs - ground
    local_correction, ground_model = _smooth_local_ground(xs, ys, global_dz)
    dz = global_dz - local_correction
    clearance = .09
    obs_keep = (dz > clearance) & (dz <= 1.60)
    gnd_keep = (dz >= -.15) & (dz <= clearance)
    x, y = xs[obs_keep], ys[obs_keep]
    supported = _supported_obstacle_points(x, y, zs[obs_keep])
    stats = {'removed_isolated_points': int((~supported).sum())}
    x, y = x[supported], y[supported]
    gx, gy = xs[gnd_keep], ys[gnd_keep]
    if len(x) < 20:
        raise SystemExit(f'too few obstacle points after z band and spatial filtering: {len(x)}')

    res = float(args.resolution)
    all_x = np.concatenate((x, gx)) if len(gx) else x
    all_y = np.concatenate((y, gy)) if len(gy) else y
    x0 = math.floor((float(all_x.min()) - args.pad) / res) * res
    y0 = math.floor((float(all_y.min()) - args.pad) / res) * res
    x1 = math.ceil((float(all_x.max()) + args.pad) / res) * res
    y1 = math.ceil((float(all_y.max()) + args.pad) / res) * res
    w = max(1, int(round((x1 - x0) / res)))
    h = max(1, int(round((y1 - y0) / res)))

    occ, removed_cells = _rasterize_obstacles(x, y, x0, y0, w, h, res, stats=stats)
    stats['removed_sparse_cells'] = removed_cells
    hull_vertices = []
    boundary_method = 'ground_supported_concave_enclosure'

    if len(gx) >= 20:
        gnd = _rasterize_xy(gx, gy, x0, y0, w, h, res)
        reachable, occ_kept, boundary, enclosed = _build_ground_supported_enclosure(
            occ, gnd, x0, y0, res)
        occ_out = occ_kept | boundary

        # Tightly crop map canvas around the enclosed indoor region + pad.
        valid = reachable | occ_out
        ry, rx = np.nonzero(valid)
        pad_px = max(4, int(round(args.pad / res)))
        r0 = max(0, int(ry.min()) - pad_px)
        r1 = min(h, int(ry.max()) + pad_px + 1)
        c0 = max(0, int(rx.min()) - pad_px)
        c1 = min(w, int(rx.max()) + pad_px + 1)
        x0 = x0 + c0 * res
        y0 = y0 + r0 * res
        reachable = reachable[r0:r1, c0:c1]
        occ_kept = occ_kept[r0:r1, c0:c1]
        boundary = boundary[r0:r1, c0:c1]
        occ_out = occ_out[r0:r1, c0:c1]
        enclosed = enclosed[r0:r1, c0:c1]
        h, w = reachable.shape
    else:
        boundary_method = 'convex_hull_of_occupied_points'
        pts = np.column_stack((x, y))
        try:
            hull = pts[ConvexHull(pts).vertices]
        except Exception:
            raise SystemExit('cannot build known-map boundary')
        hull_vertices = [[float(px), float(py)] for px, py in hull]
        mask = Image.new('L', (w, h), 0)
        poly = [((px - x0) / res, (py - y0) / res) for px, py in hull]
        ImageDraw.Draw(mask).polygon(poly, fill=255)
        inside = np.asarray(mask, bool)
        bmask = Image.new('L', (w, h), 0)
        ImageDraw.Draw(bmask).line(poly + [poly[0]], fill=255, width=1)
        boundary = np.asarray(bmask, bool)
        free = inside & ~occ & ~boundary
        reachable = _select_seed_component(free, x0, y0, res)
        if reachable is None:
            raise SystemExit('no free component inside known boundary')
        enclosed = free & ~reachable
        occ_kept = occ | enclosed
        occ_out = occ_kept | boundary

    out_root = Path(args.out_dir)
    stem = pcd.stem
    out_dir = out_root / stem
    out_dir.mkdir(parents=True, exist_ok=True)
    pgm = out_dir / f'{stem}.pgm'
    yaml = out_dir / f'{stem}.yaml'
    png = out_dir / f'{stem}.png'
    meta = out_dir / f'{stem}.json'
    # map_server PGM: 0 occupied, 254 free, 205 unknown.
    img = np.full((h, w), 205, np.uint8)
    img[reachable] = 254
    img[occ_out] = 0
    # map_server expects row 0 at top; our y0 is the lower map edge.
    Image.fromarray(np.flipud(img)).save(pgm)
    yaml.write_text(
        f'image: {pgm.name}\nresolution: {res:.6f}\n'
        f'origin: [{x0:.6f}, {y0:.6f}, 0.0]\nnegate: 0\n'
        f'occupied_thresh: 0.65\nfree_thresh: 0.196\n', encoding='utf-8')
    rgb = np.empty((h, w, 3), np.uint8)
    rgb[:] = (8, 12, 20)
    rgb[reachable] = (246, 246, 242)
    rgb[occ_kept] = (190, 150, 255)
    rgb[boundary] = (255, 64, 64)
    pim = Image.fromarray(np.flipud(rgb))
    if hull_vertices:
        pd = ImageDraw.Draw(pim)
        hull_px = [((px - x0) / res, h - 1 - (py - y0) / res) for px, py in hull_vertices]
        pd.line(hull_px + [hull_px[0]], fill=(255, 0, 0), width=2)
    pim.save(png)
    meta.write_text(json.dumps({
        'schema': 'n01.occupancy_grid.v1',
        'pcd': str(pcd), 'pgm': str(pgm), 'png': str(png),
        'resolution_m': res, 'origin': [x0, y0, 0.0],
        'size_px': [w, h], 'ground_plane': [a, b, c],
        'ground_model': ground_model,
        'ground_gap_m': GROUND_GAP_M,
        'wall_margin_m': WALL_MARGIN_M,
        'z_band': [clearance, 1.60],
        'ground_band': [-.15, clearance],
        'classification_overlap_m': 0.0,
        **stats,
        'occupied_cells': int(occ_out.sum()),
        'enclosed_unreachable_cells': int(enclosed.sum()),
        'free_cells': int(reachable.sum()),
        'boundary_method': boundary_method,
        'boundary_vertices_m': hull_vertices,
        'boundary_is_obstacle': True,
        'robot_drawn': False,
        'unknown_policy': 'ground_supported_enclosed_interior_only',
        'reachability_seed': 'map_origin_or_nearest_within_1m_or_largest_free_component',
    }, indent=2) + '\n', encoding='utf-8')
    print(f'wrote {pgm} {yaml} {png} {meta}')
    print(f'size={w}x{h} occupied={int(occ_out.sum())} enclosed={int(enclosed.sum())} free={int(reachable.sum())}')


if __name__ == '__main__':
    main()
