"""Load and decimate real runtime URDF visual meshes for Plotly Mesh3d rendering."""

from __future__ import annotations

from functools import lru_cache
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

_LIVE_NAV_DIR = str(Path(__file__).resolve().parents[2] / "src" / "n01_live_navigation")
if _LIVE_NAV_DIR not in sys.path:
    sys.path.insert(0, _LIVE_NAV_DIR)

from n01_live_navigation.urdf_projection import _resolve_mesh, origin, vector  # noqa: E402


def _box_mesh(size):
    sx, sy, sz = float(size[0]) * 0.5, float(size[1]) * 0.5, float(size[2]) * 0.5
    verts = np.array([
        [-sx, -sy, -sz], [sx, -sy, -sz], [sx, sy, -sz], [-sx, sy, -sz],
        [-sx, -sy, sz], [sx, -sy, sz], [sx, sy, sz], [-sx, sy, sz],
    ], dtype=np.float32)
    tris = np.array([
        [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
        [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7],
        [4, 5, 6], [4, 6, 7], [0, 2, 1], [0, 3, 2],
    ], dtype=np.int32)
    return verts, tris


def _cylinder_mesh(radius, length, segments=16):
    r, hz = float(radius), float(length) * 0.5
    angles = np.linspace(0.0, math.tau, segments, endpoint=False)
    bot = np.column_stack((r * np.cos(angles), r * np.sin(angles), np.full(segments, -hz)))
    top = np.column_stack((r * np.cos(angles), r * np.sin(angles), np.full(segments, hz)))
    verts = np.vstack((bot, top, [[0.0, 0.0, -hz], [0.0, 0.0, hz]])).astype(np.float32)
    bc, tc = 2 * segments, 2 * segments + 1
    tris = []
    for k in range(segments):
        kn = (k + 1) % segments
        tris.append([k, kn, segments + kn])
        tris.append([k, segments + kn, segments + k])
        tris.append([tc, segments + k, segments + kn])
        tris.append([bc, kn, k])
    return verts, np.asarray(tris, dtype=np.int32)


@lru_cache(maxsize=64)
def _load_decimated_mesh(filename: str, sx: float, sy: float, sz: float, target_tris: int = 320):
    """Load an STL/DAE mesh via Open3D and decimate it once for fast WebGL rendering."""
    path = _resolve_mesh(filename)
    import open3d as o3d

    mesh = o3d.io.read_triangle_mesh(path)
    if mesh.is_empty() or len(mesh.vertices) == 0 or len(mesh.triangles) == 0:
        return None
    if len(mesh.triangles) > target_tris:
        mesh = mesh.simplify_quadric_decimation(target_number_of_triangles=target_tris)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    verts = np.asarray(mesh.vertices, dtype=np.float32) * np.array([sx, sy, sz], dtype=np.float32)
    tris = np.asarray(mesh.triangles, dtype=np.int32)
    if not len(verts) or not len(tris):
        return None
    return verts, tris


class Urdf3DMesh:
    """Parsed URDF visual geometry with fast forward kinematics for 3D GUI display."""

    def __init__(self, xml: str, target_tris_per_link: int = 300):
        root = ET.fromstring(xml)
        self.parents: dict = {}
        self.parts: list[tuple[str, np.ndarray, np.ndarray, np.ndarray, bool]] = []
        for j in root.findall("joint"):
            child = j.find("child")
            parent = j.find("parent")
            if child is None or parent is None:
                continue
            axis_el = j.find("axis")
            self.parents[child.get("link")] = (
                parent.get("link"),
                j.get("name") or "",
                j.get("type") or "fixed",
                origin(j.find("origin")),
                vector(axis_el.get("xyz") if axis_el is not None else None, "1 0 0"),
            )
        for link in root.findall("link"):
            lname = link.get("name") or ""
            is_wheel = any(k in lname.lower() for k in ("wheel", "tire", "caster", "steer"))
            visuals = link.findall("visual")
            elements = visuals if visuals else link.findall("collision")
            for el in elements:
                g = el.find("geometry")
                if g is None:
                    continue
                tf = origin(el.find("origin"))
                loaded = None
                try:
                    if g.find("mesh") is not None:
                        m = g.find("mesh")
                        vals = [float(v) for v in (m.get("scale") or "1 1 1").split()]
                        if len(vals) != 3:
                            vals = [1.0, 1.0, 1.0]
                        t_tris = 600 if lname == "base_link" else target_tris_per_link
                        loaded = _load_decimated_mesh(
                            m.get("filename", ""), vals[0], vals[1], vals[2], t_tris
                        )
                    elif g.find("box") is not None:
                        loaded = _box_mesh(vector(g.find("box").get("size"), "0.1 0.1 0.1"))
                    elif g.find("cylinder") is not None:
                        q = g.find("cylinder")
                        loaded = _cylinder_mesh(float(q.get("radius", 0.1)), float(q.get("length", 0.1)))
                except Exception:
                    loaded = None
                if loaded is not None:
                    self.parts.append((lname, tf, loaded[0], loaded[1], is_wheel))
        if not self.parts:
            raise ValueError("URDF visual mesh empty")

    def build_local_meshes(self, joints: dict | None = None, tilt: tuple[float, float] = (0.0, 0.0)):
        """Return ground-aligned (body_mesh, wheel_mesh) in robot base_link XY with min_z == 0."""
        joints = joints or {}
        base = np.eye(4)
        base[:3, :3] = Rotation.from_euler("xyz", [float(tilt[0]), float(tilt[1]), 0.0]).as_matrix()
        transforms = {"base_link": base}

        def _tf(link_name: str) -> np.ndarray:
            if link_name in transforms:
                return transforms[link_name]
            if link_name not in self.parents:
                transforms[link_name] = base
                return base
            parent, jname, kind, t_rel, axis = self.parents[link_name]
            motion = np.eye(4)
            if kind != "fixed":
                q = float(joints.get(jname, 0.0) or 0.0)
                if math.isfinite(q) and q != 0.0:
                    norm = float(np.linalg.norm(axis))
                    unit = axis / norm if norm > 1e-9 else np.array([1.0, 0.0, 0.0])
                    if kind in ("revolute", "continuous"):
                        motion[:3, :3] = Rotation.from_rotvec(unit * q).as_matrix()
                    elif kind == "prismatic":
                        motion[:3, 3] = unit * q
            transforms[link_name] = _tf(parent) @ t_rel @ motion
            return transforms[link_name]

        groups = {False: ([], []), True: ([], [])}  # is_wheel -> (verts_list, tris_list)
        counts = {False: 0, True: 0}
        min_z = math.inf

        for lname, tf_local, verts, tris, is_wheel in self.parts:
            frame = _tf(lname) @ tf_local
            pts = (verts @ frame[:3, :3].T + frame[:3, 3]).astype(np.float32)
            if len(pts):
                min_z = min(min_z, float(pts[:, 2].min()))
                groups[is_wheel][0].append(pts)
                groups[is_wheel][1].append(tris + counts[is_wheel])
                counts[is_wheel] += len(pts)

        z_shift = -min_z if math.isfinite(min_z) else 0.0
        out = {}
        for is_wheel in (False, True):
            if groups[is_wheel][0]:
                v = np.vstack(groups[is_wheel][0])
                v[:, 2] += z_shift
                t = np.vstack(groups[is_wheel][1])
                out[is_wheel] = (v, t)
            else:
                out[is_wheel] = None
        return out[False], out[True]
