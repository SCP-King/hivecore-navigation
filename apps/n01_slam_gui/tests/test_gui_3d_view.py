"""Persistent native NiceGUI scene controller and live GUI integration tests."""

import asyncio
from pathlib import Path
import sys
from unittest.mock import Mock

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scene3d import Scene3DController


MINI_URDF = """<robot name="mini">
  <link name="base_link">
    <visual><origin xyz="0 0 .3"/><geometry><box size="1 .5 .2"/></geometry></visual>
  </link>
  <link name="front_wheel">
    <visual><origin rpy="1.5707963267948966 0 0"/><geometry><cylinder radius=".2" length=".1"/></geometry></visual>
  </link>
  <joint name="wheel_joint" type="continuous">
    <parent link="base_link"/><child link="front_wheel"/>
    <origin xyz=".3 0 .1"/><axis xyz="0 1 0"/>
  </joint>
</robot>"""

BENT_KNEE_URDF = """<robot name="bending-leg">
  <link name="base_link"><visual><origin xyz="0 0 .2"/><geometry><box size=".4 .4 .4"/></geometry></visual></link>
  <link name="foot_link"><visual><origin xyz="0 0 -.4"/><geometry><box size=".1 .1 .8"/></geometry></visual></link>
  <joint name="knee_joint" type="revolute"><parent link="base_link"/><child link="foot_link"/><origin xyz="0 0 -.2"/><axis xyz="0 1 0"/></joint>
</robot>"""


def _run_in_client(callback):
    from nicegui import Client, ui

    async def run():
        client = Client(ui.page("/scene-test"))
        try:
            with client:
                await callback()
        finally:
            client.delete()

    loop = asyncio.new_event_loop()
    try:
        asyncio.set_event_loop(loop)
        loop.run_until_complete(run())
    finally:
        loop.close()


def test_persistent_static_map_and_urdf_pose_do_not_recompile(tmp_path, monkeypatch):
    async def exercise():
        ctrl = Scene3DController(tmp_path)
        assert ctrl.live_points.visible_ is False
        assert ctrl.scene._props["grid"] is False
        assert ctrl.scene._props["background_color"] == "#07111f"
        assert "h-[320px]" in ctrl.scene.classes
        grid = np.full((20, 20), -1, np.int8)
        grid[1:19, 1:19] = 0
        grid[8:10, 2:18] = 100
        map_compile = Mock(wraps=ctrl.map_compiler.compile)
        urdf_compile = Mock(wraps=ctrl.urdf_compiler.compile)
        monkeypatch.setattr(ctrl.map_compiler, "compile", map_compile)
        monkeypatch.setattr(ctrl.urdf_compiler, "compile", urdf_compile)

        await ctrl.sync_static_map("map-1", occ_grid=(grid, 0, 0, .1), ground_z=-.4)
        static_ids = [child.id for child in ctrl.static_map_group.children]
        assert len(static_ids) == 2 and map_compile.call_count == 1
        cached_ctrl = Scene3DController(tmp_path)
        await cached_ctrl.sync_static_map(
            "map-1", occ_grid=(grid, 0, 0, .1), ground_z=-.39)
        assert cached_ctrl.ground_plane == (0.0, 0.0, -0.4)
        await ctrl.sync_static_map("map-1", occ_grid="invalid and deliberately ignored")
        assert [child.id for child in ctrl.static_map_group.children] == static_ids
        assert map_compile.call_count == 1

        # Default mode must stay on the three-primitive proxy without even
        # entering the URDF compiler.
        await ctrl.sync_urdf(MINI_URDF, enabled=False)
        proxy = ctrl.link_groups["base_link"]
        assert len(proxy.children) == 3
        assert urdf_compile.call_count == 0

        await ctrl.sync_urdf(MINI_URDF, enabled=True)
        assert {"base_link", "front_wheel"} <= ctrl.link_groups.keys()
        assert "wheel_joint" in ctrl.joint_groups
        visual_colors = [child.color for group in ctrl.link_groups.values() for child in group.children
                         if child.type == "stl"]
        assert "#e2e8f0" in visual_colors and "#334155" in visual_colors
        robot_children = [child.id for child in ctrl.robot_model_group.children]
        ctrl.sync_pose_and_joints((2, 3, .4), {"wheel_joint": .7}, (.1, -.2), -.4)
        assert (ctrl.robot_root_group.x, ctrl.robot_root_group.y, ctrl.robot_root_group.z) == (2, 3, -.4)
        assert ctrl.joint_values["wheel_joint"] == .7
        assert [child.id for child in ctrl.robot_model_group.children] == robot_children
        assert urdf_compile.call_count == 1
        await ctrl.sync_urdf(MINI_URDF, enabled=True)
        assert urdf_compile.call_count == 1
        await ctrl.sync_urdf(MINI_URDF, enabled=False)
        assert ctrl.urdf_asset is None
        assert len(ctrl.link_groups["base_link"].children) == 3
        assert urdf_compile.call_count == 1

    _run_in_client(exercise)


def test_instant_overlays_live_points_and_camera_ownership(tmp_path, monkeypatch):
    async def exercise():
        ctrl = Scene3DController(tmp_path)
        camera = Mock(wraps=ctrl.scene.move_camera)
        monkeypatch.setattr(ctrl.scene, "move_camera", camera)
        ctrl.sync_missed_points([(1, 2), (3, 4)], ground_z=-.2)
        ctrl.set_overlays(True, True, False, True, False)
        assert ctrl.missed_points.visible_ is True
        assert ctrl.radar_ring_group.visible_ is True
        assert ctrl.trail_group.visible_ is True
        assert ctrl.live_points.visible_ is False
        assert ctrl.static_map_group.visible_ is True
        ctrl.sync_pose_and_joints((1, 2, .3), ground_z=-.2)
        ctrl.sync_pose_and_joints((2, 2, .3), ground_z=-.2)
        assert camera.call_count == 0

        ctrl.set_overlays(True, False, False, False, True)
        assert camera.call_count == 1
        ctrl.sync_pose_and_joints((2.01, 2, .31), ground_z=-.2)
        assert camera.call_count == 1
        ctrl.sync_pose_and_joints((2.02, 2, .325), ground_z=-.2)
        assert camera.call_count == 2
        ctrl.sync_pose_and_joints((2.03, 2, .33), ground_z=-.2)
        assert camera.call_count == 2
        ctrl.sync_pose_and_joints((2.06, 2, .33), ground_z=-.2)
        assert camera.call_count == 3

        cloud = np.column_stack((np.arange(4000), np.zeros(4000), np.linspace(-1, 2, 4000)))
        ctrl.sync_live_points(cloud, 1, raw_3d_on=False, ground_z=0)
        assert len(ctrl.live_points.args[0]) == 2500
        assert ctrl.live_points.color == "#22d3ee"
        ctrl.set_overlays(True, False, True, False, True)
        assert ctrl.live_points.visible_ is True
        assert len(ctrl.live_points.args[1]) == 2500
        assert len({tuple(color) for color in ctrl.live_points.args[1]}) == 3

    _run_in_client(exercise)


def test_controller_applies_live_bent_knee_ground_offset(tmp_path):
    async def exercise():
        ctrl = Scene3DController(tmp_path)
        await ctrl.sync_urdf(BENT_KNEE_URDF, enabled=True)
        ctrl.sync_pose_and_joints((0, 0, 0), {"knee_joint": 0.0}, ground_z=0.0)
        straight = ctrl.robot_model_group.z
        ctrl.sync_pose_and_joints((0, 0, 0), {"knee_joint": np.pi / 2}, ground_z=0.0)
        bent = ctrl.robot_model_group.z
        assert straight == pytest.approx(1.0, abs=1e-12)
        assert bent == pytest.approx(.25, abs=1e-12)
        assert -.25 + bent == pytest.approx(0.0, abs=1e-12)

    _run_in_client(exercise)


def test_live_build_console_draw_and_layout_toggle(monkeypatch):
    pytest.importorskip("rclpy")
    from nicegui import Client
    import slam_lite_gui as gui

    monkeypatch.setattr(gui.ui, "run_javascript", Mock())
    monkeypatch.setattr(gui, "_saved_ground", None)
    monkeypatch.setattr(gui.STATE, "goal_target", (8.0, 2.0))
    monkeypatch.setattr(gui.STATE, "pose", (4.0, 5.0, 0.0))
    ground = gui.DEFAULT_NAV_GROUND
    monkeypatch.setattr(gui.STATE, "loc_pts", np.array([
        [4.0, 5.0, ground], [4.2, 5.0, ground + .5], [4.4, 5.0, ground + 2.0],
    ]))
    monkeypatch.setattr(gui.STATE, "live_pts", np.array([[5.0, 5.0, ground + .4]]))
    monkeypatch.setattr(gui.STATE, "age_of", lambda key: .1 if key == "bridge_cloud" else None)

    async def exercise(client):
        view = gui.UI.attach(client)
        try:
            gui.build_console_page()
            toggle, image, scene = (gui.UI[name] for name in ("view_layout", "map_image", "map_3d"))
            ctrl = view.caches["scene_3d"]
            assert isinstance(ctrl, Scene3DController) and scene is ctrl.scene
            assert toggle.options == ["双视图", "2D", "3D"]
            assert toggle.value == "2D"
            assert image.visible and not scene.visible
            assert "h-[560px]" in image.classes
            toggle.value = "双视图"
            assert image.visible and scene.visible
            assert "h-[320px]" in image.classes and "h-[320px]" in scene.classes
            await gui.draw_3d(force=True)
            assert ctrl.static_map_revision is not None
            assert ctrl.robot_root_group.x == 4.0 and ctrl.goal_marker.visible_
            assert gui.UI["urdf_3d_on"].value is False

            sync = Mock(wraps=ctrl.sync)
            monkeypatch.setattr(ctrl, "sync", sync)
            toggle.value = "2D"
            await gui.draw_3d(force=True)
            assert sync.call_count == 0

            gui.UI["lidar_ring_on"].value = True
            assert ctrl.radar_ring_group.visible_
            gui.UI["lidar_ring_on"].value = False
            assert not ctrl.radar_ring_group.visible_
            gui.UI["missed_on"].value = True
            assert ctrl.missed_points.visible_

            assert image.visible and not scene.visible
            toggle.value = "3D"
            assert scene.visible and not image.visible and "h-[560px]" in scene.classes
            toggle.value = "双视图"
            assert image.visible and scene.visible and "h-[320px]" in scene.classes
        finally:
            gui.UI.release(view)

    async def run():
        client = Client(gui.ui.page("/"))
        try:
            with client:
                await exercise(client)
        finally:
            client.delete()

    loop = asyncio.new_event_loop()
    try:
        asyncio.set_event_loop(loop)
        loop.run_until_complete(run())
    finally:
        loop.close()


def test_draw_3d_uses_cached_urdf_when_live_description_is_missing(tmp_path):
    import ast
    import math
    import threading
    import time
    from types import SimpleNamespace

    (tmp_path / "last_robot_description.urdf").write_text(MINI_URDF, encoding="utf-8")
    source_path = Path(__file__).resolve().parents[1] / "slam_lite_gui.py"
    tree = ast.parse(source_path.read_text(encoding="utf-8"))
    function = next(node for node in tree.body
                    if isinstance(node, ast.AsyncFunctionDef) and node.name == "draw_3d")

    class _Value:
        def __init__(self, value):
            self.value = value

    class _UI:
        available = True

        def __init__(self, controller):
            self._view = SimpleNamespace(caches={"scene_3d": controller})
            self._items = {
                "view_layout": _Value("3D"), "src": _Value("定位"),
                "map_path": _Value("/maps/fast_lio_reference.pcd"),
                "nav_pcd": _Value(""),
                "missed_on": _Value(False), "lidar_ring_on": _Value(False),
                "raw_3d_on": _Value(False), "trail_on": _Value(False),
                "urdf_3d_on": _Value(True), "chase_3d_on": _Value(False),
            }

        def __getitem__(self, key):
            return self._items[key]

        def get(self, key):
            return self._items.get(key)

        def view(self):
            return self._view

    state = SimpleNamespace(
        lock=threading.RLock(), ground_model=None,
        loc_seq=0, cloud_seq=0, live_seq=0, pose_revision=0,
        control_pose_revision=0, projection_seq=0, global_seq=0,
        plan_seq=0, goal_seq=0, mapping={"session": "—"},
        mapping_floor_cells=set(), loc_pts=np.array([[0.0, 0.0, 0.0]]),
        cloud_pts=None, live_pts=None, pose=(0.0, 0.0, 0.0),
        global_xy=np.empty((0, 2)), plan_xy=np.empty((0, 2)), trail=[],
        goal_target=None, robot_description_xml=None, projection_joints={},
        body_tilt=(0.0, 0.0), loc={"map_path": "(空)"},
        age_of=lambda _key: None,
    )
    grid = (np.zeros((4, 4), dtype=np.int8), 0.0, 0.0, 0.1, 1.0)
    grid_base = {"global": grid, "base_grid": None, "missed_xy": None}
    ground = [0.0]

    async def exercise():
        ctrl = Scene3DController(tmp_path / "assets")
        ui = _UI(ctrl)
        namespace = {
            "UI": ui, "STATE": state, "time": time, "math": math, "np": np,
            "Path": Path, "SCENE3D_CACHE_DIR": tmp_path,
            "_ROBOT_DESCRIPTION_CACHE_NAME": "last_robot_description.urdf",
            "_GRID_BASE_PTS": grid_base, "_grid_ground": lambda: ground[0],
            "_points_to_grid_layer": lambda _points: None,
            "_mapping_3d_revision": lambda *_args, **_kwargs: (("mapping", 1), True),
            "push_log": Mock(),
        }
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(source_path), "exec"), namespace)
        map_compile = Mock(wraps=ctrl.map_compiler.compile)
        monkeypatch = pytest.MonkeyPatch()
        monkeypatch.setattr(ctrl.map_compiler, "compile", map_compile)
        await namespace["draw_3d"](force=True)

        assert ctrl.urdf_asset is not None
        assert {"base_link", "front_wheel"} <= ctrl.link_groups.keys()
        first_revision = ctrl.static_map_revision
        assert first_revision == (
            "loaded_grid", "/maps/fast_lio_reference.pcd", (0.0, 0.0, 0.0))
        grid_base["global"] = (grid[0].copy(), 0.0, 0.0, 0.1, 2.0)
        ground[0] = -0.95
        await namespace["draw_3d"](force=True)
        assert ctrl.static_map_revision == (
            "loaded_grid", "/maps/fast_lio_reference.pcd", (0.0, 0.0, -0.95))
        assert ctrl.static_map_revision != first_revision
        assert ctrl.ground_plane == (0.0, 0.0, -0.95)
        assert ctrl.robot_root_group.z == pytest.approx(-0.95, abs=1e-12)
        assert map_compile.call_count == 2

        # Sub-bucket jitter must not flash/recompile the static floor.
        ground[0] = -0.951
        await namespace["draw_3d"](force=True)
        assert ctrl.static_map_revision == (
            "loaded_grid", "/maps/fast_lio_reference.pcd", (0.0, 0.0, -0.95))
        assert ctrl.ground_plane == (0.0, 0.0, -0.95)
        assert map_compile.call_count == 2
        monkeypatch.undo()

    _run_in_client(exercise)


def test_mapping_rebuild_gate_is_six_seconds_and_five_percent():
    """Exercise the pure throttle helper without requiring a ROS runtime."""
    import ast
    import math

    source_path = Path(__file__).resolve().parents[1] / "map_pipeline.py"
    tree = ast.parse(source_path.read_text(encoding="utf-8"))
    function = next(node for node in tree.body
                    if isinstance(node, ast.FunctionDef)
                    and node.name == "_mapping_3d_revision")
    namespace = {"math": math}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(source_path), "exec"), namespace)
    gate = namespace["_mapping_3d_revision"]
    cache = {}

    first, rebuild = gate(cache, 10.0, 1000, (0.0, 0.0, 0.0))
    assert rebuild
    cache.update(map_3d_mapping_revision=first, map_3d_mapping_count=1000,
                 map_3d_mapping_compile_s=10.0, map_3d_mapping_generation=1)
    assert gate(cache, 15.9, 1200, (0.0, 0.0, 0.0)) == (first, False)
    assert gate(cache, 16.0, 1049, (0.0, 0.0, 0.0)) == (first, False)
    second, rebuild = gate(cache, 16.0, 1050, (0.0, 0.0, 0.0))
    assert rebuild and second != first
    forced, rebuild = gate(cache, 10.1, 1001, (0.0, 0.0, 0.0), force=True)
    assert rebuild and forced != first


def test_draw_3d_only_2d_returns_before_scene_or_websocket_work():
    import ast

    source_path = Path(__file__).resolve().parents[1] / "slam_lite_gui.py"
    tree = ast.parse(source_path.read_text(encoding="utf-8"))
    function = next(node for node in tree.body
                    if isinstance(node, ast.AsyncFunctionDef) and node.name == "draw_3d")

    class _Layout:
        value = "2D"

    class _UiGuard:
        available = True

        def __getitem__(self, _key):
            return _Layout()

        def view(self):
            raise AssertionError("2D 模式不应访问 scene、cache 或 WebSocket")

    namespace = {"UI": _UiGuard()}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(source_path), "exec"), namespace)
    asyncio.run(namespace["draw_3d"](force=True))
