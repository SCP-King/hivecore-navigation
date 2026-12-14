import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scene3d.map_asset import StaticMapCompiler
from scene3d.urdf_asset import UrdfAssetCompiler


def _assert_binary_stl(path: Path, triangles: int):
    raw = path.read_bytes()
    assert struct.unpack("<I", raw[80:84])[0] == triangles
    assert len(raw) == 84 + 50 * triangles


def _stl_vertices(path: Path) -> np.ndarray:
    raw = path.read_bytes()[84:]
    records = np.frombuffer(raw, dtype=np.dtype([
        ("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")
    ]))
    return records["vertices"].reshape(-1, 3)


def _stl_records(path: Path) -> np.ndarray:
    return np.frombuffer(path.read_bytes()[84:], dtype=np.dtype([
        ("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")
    ]))


def test_static_map_all_triangle_normals_face_outward(tmp_path):
    """Every emitted face must survive Three.js FrontSide back-face culling."""
    resolution = 0.2
    grid = np.zeros((3, 3), dtype=np.int8)
    grid[1, 1] = 100
    asset = StaticMapCompiler(tmp_path).compile(
        "normal-directions", occ_grid=(grid, 0.0, 0.0, resolution),
        display_resolution=resolution)

    floor = _stl_records(asset.floor_stl_path)
    assert len(floor) > 0
    assert np.all(floor["normal"][:, 2] > 0.0)

    walls = _stl_records(asset.wall_stl_path)
    assert len(walls) > 0
    for triangle in walls:
        normal = triangle["normal"].astype(float)
        if normal[2] > 0.0:
            continue  # top cap
        assert normal[2] == pytest.approx(0.0, abs=1e-7)
        assert np.linalg.norm(normal[:2]) == pytest.approx(1.0, abs=1e-7)
        center = triangle["vertices"].mean(axis=0)
        outward = center[:2] + normal[:2] * (resolution * 0.1)
        inward = center[:2] - normal[:2] * (resolution * 0.1)

        def occupied(point):
            col, row = np.floor(np.asarray(point) / resolution).astype(int)
            return 0 <= row < grid.shape[0] and 0 <= col < grid.shape[1] and grid[row, col] >= 65

        assert not occupied(outward), "wall normal must point into the empty neighbor"
        assert occupied(inward), "opposite wall-normal direction must enter the wall cell"


@pytest.mark.parametrize("dtype,free,unknown", [(np.uint8, 254, 205), (np.int8, 0, -1)])
def test_static_map_compiles_grid_formats_and_reuses_revision_cache(tmp_path, dtype, free, unknown):
    occupied = 0 if dtype == np.uint8 else 100
    grid = np.full((7, 9), unknown, dtype=dtype)
    grid[1:6, 1:8] = free
    grid[2:5, 4] = occupied
    compiler = StaticMapCompiler(tmp_path)
    asset = compiler.compile(
        "map-a", (grid, -1.0, 2.0, 0.1), ground_z=-0.4,
        display_resolution=0.1)
    assert asset.floor_triangles > 0 and asset.wall_triangles > 0
    _assert_binary_stl(asset.floor_stl_path, asset.floor_triangles)
    _assert_binary_stl(asset.wall_stl_path, asset.wall_triangles)

    # A cache hit is keyed by revision and happens before invalid replacement inputs are inspected.
    cached = StaticMapCompiler(tmp_path).compile("map-a", occ_grid="not a grid", ground_z=99.0)
    assert cached == asset


def test_static_map_cloud_fallback_and_wall_box_limit(tmp_path):
    floor = np.array([(x, y, 0.0) for x in np.arange(0, .5, .1) for y in np.arange(0, .5, .1)])
    walls = np.array([(x, y, .8) for x in np.arange(0, .5, .1) for y in (0.0, .4)])
    asset = StaticMapCompiler(tmp_path).compile("cloud", static_xyz=np.vstack((floor, walls)), max_wall_boxes=2)
    assert asset.floor_triangles and asset.wall_triangles <= 24
    _assert_binary_stl(asset.wall_stl_path, asset.wall_triangles)


def test_static_map_uses_full_ground_plane_for_filtering_and_mesh_z(tmp_path):
    plane = (.1, -.05, -.4)
    xy = np.array([(x, y) for x in (0., .2, .4) for y in (0., .2, .4)])
    ground = plane[0] * xy[:, 0] + plane[1] * xy[:, 1] + plane[2]
    floor = np.column_stack((xy, ground))
    walls = np.column_stack((xy[[0, 2, 6, 8]], ground[[0, 2, 6, 8]] + .08))
    asset = StaticMapCompiler(tmp_path).compile(
        "sloped", static_xyz=np.vstack((floor, walls)), ground_plane=plane,
        display_resolution=0.1)
    assert asset.ground_plane == plane
    floor_vertices = _stl_vertices(asset.floor_stl_path)
    assert floor_vertices[:, 2] == pytest.approx(
        plane[0] * floor_vertices[:, 0] + plane[1] * floor_vertices[:, 1] + plane[2],
        abs=1e-6)
    wall_vertices = _stl_vertices(asset.wall_stl_path)
    base = wall_vertices[np.argsort(wall_vertices[:, 2])[:4]]
    assert np.min(np.abs(base[:, 2] - (
        plane[0] * base[:, 0] + plane[1] * base[:, 1] + plane[2]))) < 1e-6

    # A cache hit must report the plane that actually produced the displayed STL,
    # not a later value which happens to share the same bucket/revision.
    cached = StaticMapCompiler(tmp_path).compile(
        "sloped", static_xyz=np.vstack((floor, walls)), ground_plane=(.1, -.05, -.39),
        display_resolution=0.1)
    assert cached.ground_plane == plane


def test_wall_coarsening_does_not_expand_isolated_cells(tmp_path):
    grid = np.full((8, 8), -1, dtype=np.int8)
    grid[1, 1] = 100
    grid[4, 1:7] = 100
    asset = StaticMapCompiler(tmp_path).compile(
        "coarsened", occ_grid=(grid, 0., 0., .1), max_wall_boxes=1,
        display_resolution=0.1)
    vertices = _stl_vertices(asset.wall_stl_path)
    # The old any-pooling enlarged the isolated (1,1) return into a 40 cm box.
    # Majority coarsening removes it while retaining the supported wall run.
    assert vertices[:, 1].min() >= .4 - 1e-6


def _realistic_34x16_grid():
    grid = np.zeros((320, 680), dtype=np.int8)
    grid[:2, :] = grid[-2:, :] = grid[:, :2] = grid[:, -2:] = 100
    for col in range(100, 650, 100):
        grid[30:290, col:col + 2] = 100
        grid[145:175, col:col + 2] = 0
    for row in (80, 160, 240):
        grid[row:row + 2, 30:650] = 100
        for col in range(70, 650, 100):
            grid[row:row + 2, col:col + 20] = 0
    return grid


def test_tactical_map_is_coarse_fast_and_uniform_low_wall(tmp_path):
    grid = _realistic_34x16_grid()
    started = time.perf_counter()
    asset = StaticMapCompiler(tmp_path).compile(
        "realistic-34x16", occ_grid=(grid, 0., 0., .05))
    elapsed_ms = (time.perf_counter() - started) * 1000

    assert asset.floor_triangles < 300
    assert asset.wall_triangles < 1500
    # Generous CI guard; the same workload is expected below 10 ms on the
    # target host and is benchmarked separately from scheduler noise.
    assert elapsed_ms < 100
    wall_vertices = _stl_vertices(asset.wall_stl_path)
    assert wall_vertices[:, 2].min() == pytest.approx(0.0, abs=1e-6)
    assert wall_vertices[:, 2].max() == pytest.approx(0.85, abs=1e-6)


def test_five_centimeter_wall_stays_solid_and_noisy_doorway_stays_open(tmp_path):
    grid = np.zeros((80, 80), dtype=np.int8)
    grid[:, 20] = 100                     # continuous 5 cm (one-cell) wall
    grid[28:38, 20] = 0                   # exact 50 cm doorway
    grid[29, 20] = grid[36, 20] = 100     # sparse noise must not close it
    asset = StaticMapCompiler(tmp_path).compile(
        "doorway", occ_grid=(grid, 0., 0., .05))
    vertices = _stl_vertices(asset.wall_stl_path)

    # Each side is one merged span with no internal endpoints: no teeth/gaps.
    wall_y = np.unique(np.round(vertices[np.isclose(vertices[:, 2], .85), 1], 6))
    assert wall_y == pytest.approx([0.0, 1.4, 2.0, 4.0], abs=1e-6)
    # The exact 50 cm noisy source doorway remains entirely wall-free.
    assert not np.any((vertices[:, 1] > 1.4 + 1e-6)
                      & (vertices[:, 1] < 1.9 - 1e-6))


def test_urdf_assets_preserve_hierarchy_colors_and_exact_ground_offset(tmp_path):
    xml = """<robot name="mini">
      <material name="body_blue"><color rgba="0.1 0.2 0.3 1"/></material>
      <link name="base_link"><visual><origin xyz="0 0 0.3"/><geometry><box size="1 .5 .2"/></geometry><material name="body_blue"/></visual></link>
      <link name="front_wheel"><visual><origin rpy="1.5707963267948966 0 0"/><geometry><cylinder radius=".2" length=".1"/></geometry></visual></link>
      <joint name="wheel_joint" type="continuous"><parent link="base_link"/><child link="front_wheel"/><origin xyz=".3 0 .1"/><axis xyz="0 1 0"/></joint>
    </robot>"""
    compiler = UrdfAssetCompiler(tmp_path)
    asset = compiler.compile(xml)
    assert asset.root_link == "base_link"
    assert asset.joints[0].parent_link == "base_link"
    assert asset.joints[0].child_link == "front_wheel"
    assert asset.links["base_link"][0].color_hex == "#1a334c"
    assert asset.links["front_wheel"][0].color_hex == "#334155"
    assert asset.links["front_wheel"][0].local_aabb_min == pytest.approx((-.2, -.2, -.05))
    manifest = json.loads(next(tmp_path.glob("urdf_*.json")).read_text())
    assert manifest["links"]["front_wheel"][0]["local_aabb_max"] == pytest.approx([.2, .2, .05])
    # The axle-horizontal wheel spans [-.1, .3] in world z and is the lowest visual.
    assert asset.z_ground_offset == pytest.approx(.1, abs=1e-12)
    for visuals in asset.links.values():
        for visual in visuals:
            count = struct.unpack("<I", visual.stl_path.read_bytes()[80:84])[0]
            _assert_binary_stl(visual.stl_path, count)
    cached = UrdfAssetCompiler(tmp_path).compile(xml)
    assert cached == asset
    assert -.1 + asset.z_ground_offset == pytest.approx(0.0, abs=1e-12)


def test_live_bent_knee_ground_offset_keeps_lowest_foot_flush(tmp_path):
    xml = """<robot name="bending-leg">
      <link name="base_link"><visual><origin xyz="0 0 .2"/><geometry><box size=".4 .4 .4"/></geometry></visual></link>
      <link name="foot_link"><visual><origin xyz="0 0 -.4"/><geometry><box size=".1 .1 .8"/></geometry></visual></link>
      <joint name="knee_joint" type="revolute"><parent link="base_link"/><child link="foot_link"/><origin xyz="0 0 -.2"/><axis xyz="0 1 0"/></joint>
    </robot>"""
    asset = UrdfAssetCompiler(tmp_path).compile(xml)
    straight = asset.compute_ground_offset({"knee_joint": 0.0}, (0.0, 0.0))
    bent = asset.compute_ground_offset({"knee_joint": np.pi / 2}, (0.0, 0.0))

    assert straight == pytest.approx(1.0, abs=1e-12)
    assert bent == pytest.approx(.25, abs=1e-12)
    assert bent < straight
    # Bent foot AABB minimum is -0.25 m, hence the live lift gives 0.0 mm gap.
    assert -.25 + bent == pytest.approx(0.0, abs=1e-12)
