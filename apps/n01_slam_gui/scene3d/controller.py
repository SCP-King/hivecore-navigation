"""Persistent native NiceGUI/Three.js scene for the N-01 navigation GUI."""

from __future__ import annotations

import asyncio
import builtins
import hashlib
import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np
from nicegui import app, ui

from .map_asset import StaticMapCompiler
from .urdf_asset import JointSpec, UrdfAssetCompiler, UrdfSceneAsset


ASSET_URL = "/n01_3d_assets"
DEFAULT_CACHE_DIR = Path("/tmp/n01_gui_3d_assets")


def _register_static_files(cache_dir: Path) -> None:
    """Mount the process-wide asset endpoint once, including across reloads."""
    cache_dir.mkdir(parents=True, exist_ok=True)
    key = "_N01_GUI_3D_STATIC_FILES"
    registry = getattr(builtins, key, None)
    if not isinstance(registry, dict) or registry.get("pid") != __import__("os").getpid():
        registry = {"pid": __import__("os").getpid(), "apps": set()}
        setattr(builtins, key, registry)
    app_key = id(app)
    if app_key not in registry["apps"]:
        app.add_static_files(ASSET_URL, str(cache_dir))
        registry["apps"].add(app_key)


def _asset_url(path: Path) -> str:
    return f"{ASSET_URL}/{path.name}"


def _xyz(points: Any, limit: int = 2500) -> list[list[float]]:
    if points is None:
        return []
    array = np.asarray(points, dtype=float)
    if array.ndim != 2 or array.shape[1] < 3:
        return []
    array = array[np.isfinite(array[:, :3]).all(axis=1), :3]
    if len(array) > limit:
        array = array[np.linspace(0, len(array) - 1, limit, dtype=np.int64)]
    return array.astype(np.float32, copy=False).tolist()


def _xy(points: Any) -> list[tuple[float, float]]:
    if points is None:
        return []
    result = []
    for point in points:
        try:
            x, y = float(point[0]), float(point[1])
        except (TypeError, ValueError, IndexError):
            continue
        if math.isfinite(x) and math.isfinite(y):
            result.append((x, y))
    return result


def _rodrigues(axis: Iterable[float], angle: float) -> np.ndarray:
    axis = np.asarray(tuple(axis), dtype=float)
    norm = np.linalg.norm(axis)
    if not math.isfinite(norm) or norm <= 1e-12:
        return np.eye(3)
    x, y, z = axis / norm
    c, s, one_c = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return np.asarray([
        [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
        [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
        [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
    ])


def _euler_matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    # NiceGUI and URDF both use the fixed-axis roll/pitch/yaw convention here.
    from nicegui.elements.scene.scene_object3d import Object3D
    return np.asarray(Object3D.rotation_matrix_from_euler(*rpy), dtype=float)


async def _worker_call(function, /, *args, **kwargs):
    """Run CPU/file work off-loop while keeping headless NiceGUI test loops awake."""
    task = asyncio.create_task(asyncio.to_thread(function, *args, **kwargs))
    while not task.done():
        await asyncio.sleep(0.001)
    return task.result()


class Scene3DController:
    """Own a single persistent scene graph and synchronize independent domains."""

    def __init__(self, cache_dir: Path | str = DEFAULT_CACHE_DIR) -> None:
        self.cache_dir = Path(cache_dir)
        _register_static_files(self.cache_dir)
        self.map_compiler = StaticMapCompiler(self.cache_dir)
        self.urdf_compiler = UrdfAssetCompiler(self.cache_dir)

        self.scene = ui.scene(grid=False, background_color="#07111f").classes(
            "w-full h-[320px] rounded border border-slate-700/70")
        with self.scene:
            self.static_map_group = self.scene.group().with_name("static_map_group")
            self.robot_root_group = self.scene.group().with_name("robot_root_group")
            with self.robot_root_group:
                self.robot_model_group = self.scene.group().with_name("robot_model_group")
                self.radar_ring_group = self.scene.group().with_name("radar_ring_group").move(z=0.06)
                with self.radar_ring_group:
                    self.scene.ring(14.94, 15.0, 96).material("#e040fb", opacity=0.82, side="both")
                    self.scene.ring(0.47, 0.5, 48).material("#fb923c", opacity=0.88, side="both")
                self.radar_ring_group.visible(False)
            self.live_points = self.scene.point_cloud([], point_size=0.10).with_name("live_points")
            self.live_points.material("#22d3ee").visible(False)
            self.missed_points = self.scene.point_cloud([], point_size=0.16).with_name("missed_points")
            self.missed_points.material("#fb923c").visible(False)
            self.global_path_group = self.scene.group().with_name("global_path_group")
            self.local_path_group = self.scene.group().with_name("local_path_group")
            self.trail_group = self.scene.group().with_name("trail_group")
            self.trail_group.visible(False)
            self.goal_marker = self.scene.sphere(0.18).material("#fbbf24").with_name("goal_marker")
            self.goal_marker.visible(False)

        self.static_map_revision: Any = object()
        self.urdf_hash: str | None = None
        self.link_groups: dict[str, Any] = {}
        self.joint_groups: dict[str, Any] = {}
        self.joint_specs: dict[str, JointSpec] = {}
        self.joint_values: dict[str, float] = {}
        self.urdf_asset: UrdfSceneAsset | None = None
        self.urdf_enabled = False
        self.ground_plane: tuple[float, float, float] | None = None
        self._pose: tuple[float, float, float, float, float] | None = None
        self._camera_pose: tuple[float, float, float] | None = None
        self._chase_on = True
        self._raw_3d_on = False
        self._live_seq: Any = object()
        self._live_source: Any = None
        self._live_ground_z = 0.0
        self._missed_key: Any = object()
        self._path_revisions = {"global": object(), "local": object(), "trail": object(), "goal": object()}
        self._build_fallback_robot()

    @staticmethod
    def _delete_children(group: Any) -> None:
        for child in list(group.children):
            child.delete()

    def _build_fallback_robot(self) -> None:
        self._delete_children(self.robot_model_group)
        self.robot_model_group.move(z=0.0)
        self.link_groups.clear()
        self.joint_groups.clear()
        self.joint_specs.clear()
        self.urdf_asset = None
        with self.robot_model_group:
            fallback = self.scene.group().with_name("lightweight_robot_proxy")
            self.link_groups["base_link"] = fallback
            with fallback:
                # Exactly three cheap primitives.  The pad bottom is z=0, so
                # the proxy has a literal 0 mm ground gap.
                self.scene.cylinder(0.42, 0.42, 0.02, 20).move(z=0.01) \
                    .material("#0f172a", opacity=0.68).with_name("ground_contact_pad")
                self.scene.box(0.82, 0.56, 0.26).move(z=0.15) \
                    .material("#cbd5e1").with_name("proxy_chassis")
                self.scene.box(0.30, 0.16, 0.12).move(x=0.53, z=0.10) \
                    .material("#22d3ee").with_name("heading_nose")

    async def sync_static_map(self, revision: Any, *, occ_grid=None, floor_grid=None,
                              static_xyz=None, ground_z: float = 0.0,
                              ground_plane=None) -> None:
        if revision == self.static_map_revision:
            return
        asset = await _worker_call(
            self.map_compiler.compile, str(revision), occ_grid=occ_grid,
            floor_grid=floor_grid, static_xyz=static_xyz, ground_z=float(ground_z),
            ground_plane=ground_plane)
        if revision == self.static_map_revision:
            return
        self._delete_children(self.static_map_group)
        with self.static_map_group:
            if asset.floor_stl_path is not None:
                self.scene.stl(_asset_url(asset.floor_stl_path)).material(
                    "#1e293b").with_name("static_floor")
            if asset.wall_stl_path is not None:
                self.scene.stl(_asset_url(asset.wall_stl_path)).material(
                    "#94a3b8").with_name("static_walls")
        # Keep robot grounding tied to the plane that produced the displayed
        # STL.  In the scalar fallback, the compiled asset is authoritative
        # (including when it came from the on-disk cache).
        asset_plane = getattr(asset, "ground_plane", None)
        compiled_plane = (asset_plane if asset_plane is not None else
                          ground_plane if ground_plane is not None else
                          (0.0, 0.0, asset.ground_z))
        self.ground_plane = tuple(float(value) for value in compiled_plane)
        self.static_map_revision = revision

    async def sync_urdf(self, urdf_xml: str | None, enabled: bool = False) -> None:
        enabled = bool(enabled)
        if not enabled:
            if self.urdf_enabled or self.urdf_asset is not None:
                self._build_fallback_robot()
            self.urdf_enabled = False
            self.urdf_hash = None
            return
        self.urdf_enabled = True
        digest = hashlib.sha256(urdf_xml.encode("utf-8")).hexdigest() if urdf_xml else None
        if digest == self.urdf_hash:
            return
        if not urdf_xml:
            self._build_fallback_robot()
            self.urdf_hash = None
            return
        asset = await _worker_call(self.urdf_compiler.compile, urdf_xml)
        self._build_urdf(asset)
        self.urdf_hash = digest

    def _build_urdf(self, asset: UrdfSceneAsset) -> None:
        self._delete_children(self.robot_model_group)
        self.link_groups.clear()
        self.joint_groups.clear()
        self.joint_specs = {joint.name: joint for joint in asset.joints}
        self.urdf_asset = asset
        self.joint_values.clear()
        children = {joint.child_link: joint for joint in asset.joints}
        by_parent: dict[str, list[JointSpec]] = {}
        for joint in asset.joints:
            by_parent.setdefault(joint.parent_link, []).append(joint)

        def build_link(name: str, parent_group: Any) -> None:
            with parent_group:
                link_group = self.scene.group().with_name(f"link:{name}")
            self.link_groups[name] = link_group
            with link_group:
                for visual in asset.links.get(name, ()):
                    self.scene.stl(_asset_url(visual.stl_path)).move(*visual.origin_xyz) \
                        .rotate(*visual.origin_rpy).material(visual.color_hex).with_name(f"visual:{name}")
            for joint in by_parent.get(name, ()):
                with link_group:
                    joint_group = self.scene.group().with_name(f"joint:{joint.name}") \
                        .move(*joint.origin_xyz).rotate(*joint.origin_rpy)
                self.joint_groups[joint.name] = joint_group
                build_link(joint.child_link, joint_group)

        self.robot_model_group.move(z=asset.z_ground_offset)
        build_link(asset.root_link, self.robot_model_group)
        # Keep malformed/disconnected but renderable links visible without disturbing the tree.
        for name in asset.links:
            if name not in self.link_groups and name not in children:
                build_link(name, self.robot_model_group)

    def sync_pose_and_joints(self, pose: Any, joints: dict[str, float] | None = None,
                             tilt: Any = (0.0, 0.0), ground_z: float = 0.0) -> None:
        valid_pose = None
        valid_tilt = (0.0, 0.0)
        try:
            candidate_tilt = (float(tilt[0]), float(tilt[1]))
            if all(math.isfinite(value) for value in candidate_tilt):
                valid_tilt = candidate_tilt
        except (TypeError, ValueError, IndexError):
            pass
        if pose is not None:
            try:
                x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
                roll, pitch = valid_tilt
                if all(math.isfinite(v) for v in (x, y, yaw, roll, pitch, ground_z)):
                    valid_pose = (x, y, yaw, roll, pitch)
            except (TypeError, ValueError, IndexError):
                pass
        if valid_pose is not None:
            x, y, yaw, roll, pitch = valid_pose
            surface_z = float(ground_z)
            if self.ground_plane is not None:
                a, b, c = self.ground_plane
                surface_z = a * x + b * y + c
            if not math.isfinite(surface_z):
                surface_z = float(ground_z)
            # The tactical proxy remains planar so its z=0 contact pad cannot
            # be tilted into a floating/below-ground pose. Fine URDF mode keeps
            # the measured body tilt and its live AABB grounding correction.
            display_roll, display_pitch = ((roll, pitch) if self.urdf_asset is not None
                                           else (0.0, 0.0))
            self.robot_root_group.move(x, y, surface_z).rotate(
                display_roll, display_pitch, yaw)
            self._pose = valid_pose

        if self.urdf_asset is not None:
            self.robot_model_group.move(
                z=self.urdf_asset.compute_ground_offset(joints, valid_tilt))

        for name, group in self.joint_groups.items():
            spec = self.joint_specs[name]
            try:
                value = float((joints or {}).get(name, 0.0))
            except (TypeError, ValueError):
                value = 0.0
            if not math.isfinite(value) or self.joint_values.get(name) == value:
                continue
            origin_R = _euler_matrix(spec.origin_rpy)
            if spec.joint_type in ("revolute", "continuous"):
                group.rotate_R((origin_R @ _rodrigues(spec.axis_xyz, value)).tolist())
            elif spec.joint_type == "prismatic":
                delta = origin_R @ (np.asarray(spec.axis_xyz, dtype=float) * value)
                group.move(*(np.asarray(spec.origin_xyz) + delta).tolist())
            self.joint_values[name] = value
        self._update_chase_camera(force=False)

    def _update_chase_camera(self, force: bool) -> None:
        if not self._chase_on or self._pose is None:
            return
        x, y, yaw, _, _ = self._pose
        previous = self._camera_pose
        if not force and previous is not None:
            angle = abs(math.atan2(math.sin(yaw - previous[2]), math.cos(yaw - previous[2])))
            if math.hypot(x - previous[0], y - previous[1]) < 0.03 and angle < 0.02:
                return
        ground_z = self.robot_root_group.z
        self.scene.move_camera(
            x=x - 5.2 * math.cos(yaw), y=y - 5.2 * math.sin(yaw), z=ground_z + 2.8,
            look_at_x=x + 2.5 * math.cos(yaw), look_at_y=y + 2.5 * math.sin(yaw),
            look_at_z=ground_z + 0.6, duration=0.15)
        self._camera_pose = (x, y, yaw)

    def sync_live_points(self, points: Any, revision: Any, *, raw_3d_on: bool | None = None,
                         ground_z: float = 0.0) -> None:
        raw = self._raw_3d_on if raw_3d_on is None else bool(raw_3d_on)
        key = (revision, raw, float(ground_z) if raw else None)
        if key == self._live_seq:
            return
        self._live_source, self._live_ground_z = points, float(ground_z)
        pts = _xyz(points)
        if raw:
            xyz = np.asarray(pts, dtype=np.float32)
            colors = np.empty((len(xyz), 3), dtype=np.float32)
            colors[:] = (0.392, 0.455, 0.545)  # #64748b
            if len(xyz):
                colors[xyz[:, 2] <= ground_z + 1.60] = (0.753, 0.518, 0.988)  # #c084fc
                colors[xyz[:, 2] <= ground_z + 0.06] = (0.580, 0.639, 0.722)  # #94a3b8
            self.live_points.set_points(pts, colors.tolist())
        else:
            self.live_points.set_points(pts)
            self.live_points.material("#22d3ee")
        self._live_seq = key

    def _sync_path(self, group: Any, points: Any, revision: Any, name: str,
                   color: str, z: float) -> None:
        key = (revision, float(z))
        if key == self._path_revisions[name]:
            return
        self._delete_children(group)
        coords = _xy(points)
        with group:
            for first, second in zip(coords, coords[1:]):
                self.scene.line([first[0], first[1], z], [second[0], second[1], z]).material(color)
        self._path_revisions[name] = key

    def sync_paths(self, *, global_xy=None, global_revision=None, local_xy=None,
                   local_revision=None, trail=None, trail_revision=None, goal=None,
                   goal_revision=None, ground_z: float = 0.0) -> None:
        self._sync_path(self.global_path_group, global_xy, global_revision, "global", "#38bdf8", ground_z + 0.08)
        self._sync_path(self.local_path_group, local_xy, local_revision, "local", "#4ade80", ground_z + 0.12)
        self._sync_path(self.trail_group, trail, trail_revision, "trail", "#94a3b8", ground_z + 0.05)
        goal_key = (goal_revision, float(ground_z))
        if goal_key != self._path_revisions["goal"]:
            points = _xy([goal] if goal is not None else None)
            self.goal_marker.visible(bool(points))
            if points:
                self.goal_marker.move(points[0][0], points[0][1], ground_z + 0.35)
            self._path_revisions["goal"] = goal_key

    def sync_missed_points(self, missed_xy: Any, ground_z: float = 0.0) -> None:
        coords = _xy(missed_xy)[:600]
        key = (tuple(coords), float(ground_z))
        if key == self._missed_key:
            return
        self.missed_points.set_points([[x, y, ground_z + 0.10] for x, y in coords])
        self.missed_points.material("#fb923c")
        self._missed_key = key

    def set_overlays(self, missed_on: bool, lidar_ring_on: bool, raw_3d_on: bool,
                     trail_on: bool, chase_on: bool) -> None:
        self.missed_points.visible(bool(missed_on))
        self.radar_ring_group.visible(bool(lidar_ring_on))
        self.trail_group.visible(bool(trail_on))
        raw_changed = self._raw_3d_on != bool(raw_3d_on)
        chase_entered = not self._chase_on and bool(chase_on)
        self._raw_3d_on = bool(raw_3d_on)
        self.live_points.visible(self._raw_3d_on)
        # The solid floor/walls remain the context in the default clean view.
        self.static_map_group.visible(True)
        self._chase_on = bool(chase_on)
        if raw_changed:
            old_revision = self._live_seq[0] if isinstance(self._live_seq, tuple) else self._live_seq
            self._live_seq = object()
            self.sync_live_points(self._live_source, old_revision, raw_3d_on=self._raw_3d_on,
                                  ground_z=self._live_ground_z)
        if chase_entered:
            self._update_chase_camera(force=True)

    async def sync(self, snapshot: dict[str, Any]) -> None:
        """Synchronize a GUI snapshot without coupling independent revisions."""
        self.set_overlays(
            snapshot.get("missed_on", False), snapshot.get("lidar_ring_on", False),
            snapshot.get("raw_3d_on", False), snapshot.get("trail_on", False),
            snapshot.get("chase_on", True))
        await self.sync_static_map(
            snapshot.get("static_map_rev"), occ_grid=snapshot.get("occ_grid"),
            floor_grid=snapshot.get("floor_grid"), static_xyz=snapshot.get("static_xyz"),
            ground_z=snapshot.get("ground_z", 0.0),
            ground_plane=snapshot.get("ground_plane"))
        await self.sync_urdf(snapshot.get("urdf_xml"), snapshot.get("urdf_3d_on", False))
        self.sync_pose_and_joints(snapshot.get("pose"), snapshot.get("joints"), snapshot.get("tilt", (0, 0)),
                                  snapshot.get("ground_z", 0.0))
        self.sync_live_points(snapshot.get("live_pts"), snapshot.get("live_seq"),
                              raw_3d_on=snapshot.get("raw_3d_on", False),
                              ground_z=snapshot.get("ground_z", 0.0))
        self.sync_missed_points(snapshot.get("missed_xy"), snapshot.get("ground_z", 0.0))
        self.sync_paths(
            global_xy=snapshot.get("global_xy"), global_revision=snapshot.get("global_seq"),
            local_xy=snapshot.get("plan_xy"), local_revision=snapshot.get("plan_seq"),
            trail=snapshot.get("trail"), trail_revision=snapshot.get("trail_seq"),
            goal=snapshot.get("goal"), goal_revision=snapshot.get("goal_seq"),
            ground_z=snapshot.get("ground_z", 0.0))
