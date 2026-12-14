"""Compile URDF visuals into reusable local-frame binary STL assets."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import sys
import threading
import uuid
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from functools import cached_property
from pathlib import Path
from typing import Any

import numpy as np

from .map_asset import write_binary_stl

_URDF_COMPILE_LOCK = threading.Lock()


@dataclass(frozen=True)
class LinkVisualAsset:
    link_name: str
    stl_path: Path
    color_hex: str
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    local_aabb_min: tuple[float, float, float]
    local_aabb_max: tuple[float, float, float]


@dataclass(frozen=True)
class JointSpec:
    name: str
    parent_link: str
    child_link: str
    joint_type: str
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    axis_xyz: tuple[float, float, float]


@dataclass(frozen=True)
class UrdfSceneAsset:
    xml_hash: str
    root_link: str
    z_ground_offset: float
    links: dict[str, list[LinkVisualAsset]]
    joints: list[JointSpec]

    @cached_property
    def _ground_fk(self):
        """Prepacked immutable arrays used by the live, allocation-light FK."""
        names = list(dict.fromkeys(
            [self.root_link]
            + [name for joint in self.joints for name in (joint.parent_link, joint.child_link)]
            + list(self.links)))
        link_index = {name: index for index, name in enumerate(names)}
        parent = np.asarray([link_index[joint.parent_link] for joint in self.joints], np.intp)
        child = np.asarray([link_index[joint.child_link] for joint in self.joints], np.intp)
        origin_r = np.asarray([_rotation(joint.origin_rpy) for joint in self.joints])
        origin_t = np.asarray([joint.origin_xyz for joint in self.joints], dtype=float)
        axes = np.asarray([joint.axis_xyz for joint in self.joints], dtype=float)
        if len(axes):
            norms = np.linalg.norm(axes, axis=1)
            axes = axes / np.where(norms > 1e-12, norms, 1.0)[:, None]
        kinds = np.asarray([1 if joint.joint_type in ("revolute", "continuous") else
                            2 if joint.joint_type == "prismatic" else 0 for joint in self.joints])

        joint_by_child = {joint.child_link: index for index, joint in enumerate(self.joints)}
        depth_cache = {self.root_link: 0}
        def depth(name: str) -> int:
            if name not in depth_cache:
                index = joint_by_child.get(name)
                depth_cache[name] = depth(self.joints[index].parent_link) + 1 if index is not None else 0
            return depth_cache[name]
        levels = tuple(np.asarray([index for index, joint in enumerate(self.joints)
                                   if depth(joint.child_link) == level], np.intp)
                       for level in range(1, max((depth(j.child_link) for j in self.joints), default=0) + 1))

        signs = np.asarray(((0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0),
                            (0, 0, 1), (1, 0, 1), (0, 1, 1), (1, 1, 1)), dtype=float)
        corners, corner_links = [], []
        for link_name, visuals in self.links.items():
            for visual in visuals:
                lo, hi = np.asarray(visual.local_aabb_min), np.asarray(visual.local_aabb_max)
                points = lo + signs * (hi - lo)
                visual_r = _rotation(visual.origin_rpy)
                corners.append(points @ visual_r.T + np.asarray(visual.origin_xyz))
                corner_links.extend([link_index[link_name]] * 8)
        return (parent, child, origin_r, origin_t, axes, kinds, levels,
                np.vstack(corners) if corners else np.empty((0, 3)),
                np.asarray(corner_links, np.intp))

    def compute_ground_offset(self, joints: dict[str, float] | None = None,
                              tilt: tuple[float, float] = (0.0, 0.0)) -> float:
        """Return the model-local Z lift which puts its lowest AABB corner at Z=0."""
        if not self.links:
            return 0.0
        values = joints or {}
        roll, pitch = (float(tilt[0]), float(tilt[1]))
        tilt_rotation = _rotation((roll, pitch, 0.0))
        parent, child, origin_r, origin_t, axes, kinds, levels, corners, corner_links = self._ground_fk
        count = max(int(parent.max(initial=-1)), int(child.max(initial=-1)),
                    int(corner_links.max(initial=-1))) + 1
        rotations = np.repeat(np.eye(3)[None, :, :], max(count, 1), axis=0)
        translations = np.zeros((max(count, 1), 3), dtype=float)
        try:
            q = np.asarray([values.get(joint.name, 0.0) for joint in self.joints], dtype=float)
        except (TypeError, ValueError):
            q = np.zeros(len(self.joints), dtype=float)
            for index, joint in enumerate(self.joints):
                try:
                    q[index] = float(values.get(joint.name, 0.0))
                except (TypeError, ValueError):
                    pass
        q[~np.isfinite(q)] = 0.0
        for indices in levels:
            pre_r = rotations[parent[indices]] @ origin_r[indices]
            translations[child[indices]] = (
                np.einsum("nij,nj->ni", rotations[parent[indices]], origin_t[indices])
                + translations[parent[indices]])
            motion = np.repeat(np.eye(3)[None, :, :], len(indices), axis=0)
            revolute = kinds[indices] == 1
            if revolute.any():
                axis = axes[indices[revolute]]
                x, y, z = axis.T
                c, s = np.cos(q[indices[revolute]]), np.sin(q[indices[revolute]])
                d = 1.0 - c
                motion[revolute] = np.stack((
                    c+x*x*d, x*y*d-z*s, x*z*d+y*s,
                    y*x*d+z*s, c+y*y*d, y*z*d-x*s,
                    z*x*d-y*s, z*y*d+x*s, c+z*z*d), axis=1).reshape(-1, 3, 3)
            rotations[child[indices]] = pre_r @ motion
            prismatic = kinds[indices] == 2
            if prismatic.any():
                selected = indices[prismatic]
                translations[child[selected]] += np.einsum(
                    "nij,nj->ni", pre_r[prismatic], axes[selected] * q[selected, None])

        tilt_z = tilt_rotation[2]
        point_r = rotations[corner_links]
        z_values = (np.einsum("j,njk,nk->n", tilt_z, point_r, corners)
                    + translations[corner_links] @ tilt_z)
        min_z = float(z_values.min())
        # robot_model_group is translated along the already tilted local Z axis.
        vertical_scale = float(tilt_rotation[2, 2])
        return -min_z / vertical_scale if abs(vertical_scale) > 1e-9 else -min_z


def _vector(text: str | None, default: str = "0 0 0") -> tuple[float, float, float]:
    values = tuple(float(x) for x in (text or default).split())
    if len(values) != 3 or not np.isfinite(values).all():
        raise ValueError("URDF vector must have three finite values")
    return values


def _origin(element: ET.Element | None):
    if element is None:
        return _vector(None), _vector(None)
    return _vector(element.get("xyz")), _vector(element.get("rpy"))


def _rotation(rpy):
    roll, pitch, yaw = rpy
    sr, cr, sp, cp, sy, cy = math.sin(roll), math.cos(roll), math.sin(pitch), math.cos(pitch), math.sin(yaw), math.cos(yaw)
    return np.array(((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                     (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                     (-sp, cp * sr, cp * cr)))


def _transform(xyz, rpy):
    result = np.eye(4)
    result[:3, :3] = _rotation(rpy)
    result[:3, 3] = xyz
    return result


def _box(size):
    x, y, z = np.asarray(size, float) / 2.0
    vertices = np.array(((-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z),
                         (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)))
    triangles = np.array(((0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
                          (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
                          (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)))
    return vertices, triangles


def _cylinder(radius: float, length: float, segments: int = 32):
    angles = np.arange(segments) * 2.0 * math.pi / segments
    ring = np.column_stack((radius * np.cos(angles), radius * np.sin(angles)))
    vertices = np.vstack((np.column_stack((ring, np.full(segments, -length / 2))),
                          np.column_stack((ring, np.full(segments, length / 2))),
                          (0, 0, -length / 2), (0, 0, length / 2)))
    triangles = []
    for i in range(segments):
        j = (i + 1) % segments
        triangles.extend(((i, j, segments + j), (i, segments + j, segments + i),
                          (2 * segments, j, i), (2 * segments + 1, segments + i, segments + j)))
    return vertices, np.asarray(triangles, np.int64)


def _color(element: ET.Element, named: dict[str, str], link_name: str) -> str:
    material = element.find("material")
    if material is not None:
        rgba = material.find("color")
        if rgba is not None and rgba.get("rgba"):
            values = [float(v) for v in rgba.get("rgba", "").split()]
            if len(values) >= 3:
                rgb = [max(0, min(255, int(round(v * 255)))) for v in values[:3]]
                return "#" + "".join(f"{v:02x}" for v in rgb)
        if material.get("name") in named:
            return named[material.get("name")]
    low = link_name.lower()
    return "#334155" if any(word in low for word in ("wheel", "tire", "tyre", "steer")) else "#e2e8f0"


def _mesh_resolver():
    repo_root = Path(__file__).resolve().parents[3]
    package_root = repo_root / "src" / "n01_live_navigation"
    package_text = str(package_root)
    if package_text not in sys.path:
        sys.path.insert(0, package_text)
    from n01_live_navigation.urdf_projection import _resolve_mesh
    return _resolve_mesh


class UrdfAssetCompiler:
    def __init__(self, cache_dir: Path, target_tris_base: int = 800, target_tris_link: int = 300):
        self.cache_dir = Path(cache_dir)
        self.target_tris_base = int(target_tris_base)
        self.target_tris_link = int(target_tris_link)

    def _cached(self, digest: str) -> UrdfSceneAsset | None:
        try:
            raw = json.loads((self.cache_dir / f"urdf_{digest}.json").read_text(encoding="utf-8"))
            links = {name: [LinkVisualAsset(item["link_name"], Path(item["stl_path"]), item["color_hex"],
                                                   tuple(item["origin_xyz"]), tuple(item["origin_rpy"]),
                                                   tuple(item["local_aabb_min"]), tuple(item["local_aabb_max"]))
                            for item in items] for name, items in raw["links"].items()}
            if any(not visual.stl_path.is_file() for items in links.values() for visual in items):
                return None
            joints = [JointSpec(**{**item, "origin_xyz": tuple(item["origin_xyz"]),
                                    "origin_rpy": tuple(item["origin_rpy"]),
                                    "axis_xyz": tuple(item["axis_xyz"])}) for item in raw["joints"]]
            return UrdfSceneAsset(raw["xml_hash"], raw["root_link"], float(raw["z_ground_offset"]), links, joints)
        except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
            return None

    def compile(self, urdf_xml: str) -> UrdfSceneAsset:
        with _URDF_COMPILE_LOCK:
            return self._compile_locked(urdf_xml)

    def _compile_locked(self, urdf_xml: str) -> UrdfSceneAsset:
        digest = hashlib.sha256(urdf_xml.encode("utf-8")).hexdigest()
        cached = self._cached(digest)
        if cached is not None:
            return cached
        root = ET.fromstring(urdf_xml)
        self.cache_dir.mkdir(parents=True, exist_ok=True)

        named_materials: dict[str, str] = {}
        for material in root.findall("material"):
            color = material.find("color")
            if material.get("name") and color is not None and color.get("rgba"):
                values = [float(v) for v in color.get("rgba", "").split()]
                if len(values) >= 3:
                    rgb = [max(0, min(255, int(round(v * 255)))) for v in values[:3]]
                    named_materials[material.get("name")] = "#" + "".join(f"{v:02x}" for v in rgb)

        joints = []
        child_links = set()
        for joint in root.findall("joint"):
            parent, child = joint.find("parent"), joint.find("child")
            if parent is None or child is None:
                continue
            xyz, rpy = _origin(joint.find("origin"))
            axis = _vector(joint.find("axis").get("xyz") if joint.find("axis") is not None else None, "1 0 0")
            spec = JointSpec(joint.get("name", ""), parent.get("link", ""), child.get("link", ""),
                             joint.get("type", "fixed"), xyz, rpy, axis)
            joints.append(spec)
            child_links.add(spec.child_link)
        link_names = [link.get("name", "") for link in root.findall("link")]
        roots = [name for name in link_names if name and name not in child_links]
        if not roots:
            raise ValueError("URDF has no root link")
        root_link = roots[0]

        links: dict[str, list[LinkVisualAsset]] = {}
        geometry_vertices: dict[str, list[tuple[np.ndarray, tuple, tuple]]] = {}
        resolver = None
        for link in root.findall("link"):
            name = link.get("name", "")
            elements = link.findall("visual") or link.findall("collision")
            for index, element in enumerate(elements):
                geometry = element.find("geometry")
                if geometry is None:
                    continue
                box, cylinder, mesh_element = geometry.find("box"), geometry.find("cylinder"), geometry.find("mesh")
                if box is not None:
                    size = _vector(box.get("size"), "")
                    if min(size) <= 0:
                        raise ValueError("URDF box dimensions must be positive")
                    vertices, triangles = _box(size)
                elif cylinder is not None:
                    radius, length = float(cylinder.get("radius", "0")), float(cylinder.get("length", "0"))
                    if radius <= 0 or length <= 0:
                        raise ValueError("URDF cylinder dimensions must be positive")
                    vertices, triangles = _cylinder(radius, length)
                elif mesh_element is not None:
                    if resolver is None:
                        resolver = _mesh_resolver()
                    import open3d as o3d
                    mesh = o3d.io.read_triangle_mesh(str(resolver(mesh_element.get("filename", ""))))
                    if mesh.is_empty() or not len(mesh.triangles):
                        raise ValueError(f"URDF mesh is empty: {mesh_element.get('filename', '')}")
                    mesh.remove_degenerate_triangles()
                    mesh.remove_unreferenced_vertices()
                    target = self.target_tris_base if name == root_link or any(x in name.lower() for x in ("base", "body", "chassis")) else self.target_tris_link
                    if target > 0 and len(mesh.triangles) > target:
                        mesh = mesh.simplify_quadric_decimation(target)
                        mesh.remove_degenerate_triangles()
                        mesh.remove_unreferenced_vertices()
                    vertices, triangles = np.asarray(mesh.vertices).copy(), np.asarray(mesh.triangles).copy()
                    scale = np.asarray(_vector(mesh_element.get("scale"), "1 1 1"))
                    vertices *= scale
                else:
                    continue
                xyz, rpy = _origin(element.find("origin"))
                safe_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", name) or "link"
                stl_path = self.cache_dir / f"urdf_{digest}_{safe_name}_{index}.stl"
                write_binary_stl(stl_path, vertices, triangles)
                local_min = tuple(float(v) for v in np.min(vertices, axis=0))
                local_max = tuple(float(v) for v in np.max(vertices, axis=0))
                asset = LinkVisualAsset(name, stl_path, _color(element, named_materials, name), xyz, rpy,
                                        local_min, local_max)
                links.setdefault(name, []).append(asset)
                geometry_vertices.setdefault(name, []).append((vertices, xyz, rpy))

        joint_by_child = {joint.child_link: joint for joint in joints}
        transforms = {root_link: np.eye(4)}
        visiting = set()
        def link_transform(name: str):
            if name in transforms:
                return transforms[name]
            if name in visiting or name not in joint_by_child:
                raise ValueError(f"URDF joint hierarchy cannot resolve link: {name}")
            visiting.add(name)
            joint = joint_by_child[name]
            transforms[name] = link_transform(joint.parent_link) @ _transform(joint.origin_xyz, joint.origin_rpy)
            visiting.remove(name)
            return transforms[name]

        min_z = math.inf
        for link_name, geometries in geometry_vertices.items():
            base = link_transform(link_name)
            for vertices, xyz, rpy in geometries:
                frame = base @ _transform(xyz, rpy)
                world = vertices @ frame[:3, :3].T + frame[:3, 3]
                if len(world):
                    min_z = min(min_z, float(world[:, 2].min()))
        z_offset = -min_z if math.isfinite(min_z) else 0.0
        asset = UrdfSceneAsset(digest, root_link, z_offset, links, joints)

        raw: dict[str, Any] = asdict(asset)
        for items in raw["links"].values():
            for item in items:
                item["stl_path"] = str(item["stl_path"])
        manifest = self.cache_dir / f"urdf_{digest}.json"
        tmp = manifest.with_name(f".{manifest.name}.{os.getpid()}.{uuid.uuid4().hex[:8]}.tmp")
        tmp.write_text(json.dumps(raw, sort_keys=True), encoding="utf-8")
        tmp.replace(manifest)
        return asset
