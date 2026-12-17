"""Generate binary STL render meshes alongside a versioned cache."""
import errno
import hashlib
import os
from pathlib import Path
import tempfile

import numpy as np

_DEFAULT_CACHE = Path("/home/demo/lyy/n01_runtime/mesh_lod_cache")


def decimate_stl_cached(
    source_stl: Path, *, max_triangles: int = 2500, cache_dir: Path | None = None,
) -> Path:
    """Return a cached render mesh or the source when it is already small."""
    if max_triangles < 1:
        raise ValueError("max_triangles must be positive")
    stat = source_stl.stat()
    path_hash = hashlib.sha256(os.fsencode(source_stl.resolve())).hexdigest()
    filename = f"v1-{path_hash}-{stat.st_mtime_ns}-{stat.st_size}-{max_triangles}.stl"
    if cache_dir is not None:
        return _cached_stl(source_stl, max_triangles, cache_dir / filename)
    try:
        return _cached_stl(source_stl, max_triangles, _DEFAULT_CACHE / filename)
    except OSError as exc:
        if exc.errno not in (errno.EACCES, errno.EPERM, errno.EROFS, errno.ENOTDIR):
            raise
    return _cached_stl(source_stl, max_triangles,
                       Path(tempfile.gettempdir()) / "mesh_lod_cache" / filename)


def _cached_stl(source: Path, limit: int, cached: Path) -> Path:
    if cached.is_file() and cached.stat().st_size > 0:
        return cached
    cached.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(dir=cached.parent, suffix=".stl")
    os.close(fd)
    try:
        import open3d as o3d

        mesh = o3d.io.read_triangle_mesh(str(source))
        count = len(mesh.triangles)
        if 0 < count <= limit:
            return source
        if not count:
            raise ValueError(f"STL contains no triangles: {source}")
        mesh = _simplify(o3d, mesh, count, limit)
        mesh.compute_vertex_normals()
        if not o3d.io.write_triangle_mesh(str(temporary), mesh, write_ascii=False):
            raise OSError(f"could not write STL: {temporary}")
        os.replace(temporary, cached)
    finally:
        Path(temporary).unlink(missing_ok=True)
    return cached


def _simplify(o3d, mesh, count, limit):
    lower, upper = mesh.get_min_bound(), mesh.get_max_bound()
    span = upper - lower
    axes = span > 0
    mesh.remove_duplicated_vertices().remove_degenerate_triangles().remove_duplicated_triangles()
    best, error = None, np.inf
    for candidate in _candidates(o3d, mesh, count, limit, max(span)):
        if not 0 < len(candidate.triangles) <= limit:
            continue
        candidate.remove_unreferenced_vertices()
        lo, hi = candidate.get_min_bound(), candidate.get_max_bound()
        if np.any(hi[axes] <= lo[axes]):
            continue
        deviation = np.maximum(np.abs(lo - lower), np.abs(hi - upper))
        difference = np.max(deviation[axes] / span[axes])
        if difference < error:
            best, error = candidate, difference
        if error <= 0.025:
            break
    if best is None:
        raise ValueError(f"could not simplify STL to {limit} triangles")

    # Retain the CAD envelope and link origin after the edge collapses.
    vertices = np.asarray(best.vertices)
    vertices[:, axes] = ((vertices[:, axes] - vertices.min(axis=0)[axes])
                         * (span[axes] / np.ptp(vertices, axis=0)[axes]) + lower[axes])
    vertices[:, ~axes] = lower[~axes]
    return best


def _candidates(o3d, mesh, count, limit, span):
    if count <= 200_000:
        yield _quadric(o3d.geometry.TriangleMesh(mesh), limit)
    contraction = o3d.geometry.SimplificationContraction.Quadric
    for divisions in (45, 32, 24, 17, 14, 12, 10, 8, 5, 3, 2, 1):
        yield _quadric(mesh.simplify_vertex_clustering(span / divisions, contraction), limit)


def _quadric(mesh, limit):
    if len(mesh.triangles) > limit:
        mesh = mesh.remove_non_manifold_edges().simplify_quadric_decimation(limit)
    return mesh
