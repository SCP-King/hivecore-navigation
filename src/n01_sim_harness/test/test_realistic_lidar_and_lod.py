from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
from struct import unpack
from time import perf_counter
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET

from builtin_interfaces.msg import Time
import numpy as np
import open3d as o3d
from PIL import Image
import pytest
from scipy.spatial.transform import Rotation

from n01_sim_harness.actor_markers import build_lidar_fov_markers
from n01_sim_harness.lidar_model import LidarConfig, sensor_origin, simulate_livox_scan
from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_sim_harness.mesh_lod import decimate_stl_cached
from n01_sim_harness.sim_sensors import cloud_pair, lidar_mount_transform, sensor_pose
from n01_sim_harness.sim_stack import scenario_cases
from n01_sim_harness.urdf_assets import R3_PACKAGE, load_r2_urdf, load_r3_urdf


def _triangles(path):
    with path.open("rb") as stream:
        stream.seek(80)
        count, = unpack("<I", stream.read(4))
    if path.stat().st_size == 84 + 50 * count:
        return count
    return len(o3d.io.read_triangle_mesh(str(path)).triangles)


def test_r3_base_lod_preserves_dimensions_and_reuses_cache(tmp_path, monkeypatch):
    source = R3_PACKAGE / "meshes/base_link.STL"
    before = source.stat()
    checksum = hashlib.sha256(source.read_bytes()).digest()
    lod = decimate_stl_cached(source, cache_dir=tmp_path)
    assert lod != source and lod.parent == tmp_path
    assert source.stat().st_size > 20_000_000
    assert 0 < _triangles(lod) <= 2500
    assert lod.stat().st_size < 1_000_000
    original = o3d.io.read_triangle_mesh(str(source)).get_axis_aligned_bounding_box()
    simplified = o3d.io.read_triangle_mesh(str(lod)).get_axis_aligned_bounding_box()
    np.testing.assert_allclose(simplified.get_extent(), original.get_extent(), rtol=0.03)
    monkeypatch.setattr(o3d.io, "read_triangle_mesh",
                        lambda *_: pytest.fail("cache hit reopened the STL"))
    assert decimate_stl_cached(source, cache_dir=tmp_path) == lod
    assert list(tmp_path.iterdir()) == [lod]
    assert (source.stat().st_mtime_ns, source.stat().st_size) == (before.st_mtime_ns, before.st_size)
    assert hashlib.sha256(source.read_bytes()).digest() == checksum


@pytest.mark.parametrize("load", [load_r2_urdf, load_r3_urdf])
def test_urdf_lod_reduces_mesh_totals(load):
    def asset_paths(use_lod):
        xml = load(use_lod=use_lod)
        assert "package://" not in xml
        paths = set()
        for mesh in ET.fromstring(xml).iter("mesh"):
            uri = urlsplit(mesh.attrib["filename"])
            path = Path(unquote(uri.path))
            assert uri.scheme == "file" and not uri.netloc
            assert path.suffix.lower() == ".stl" and path.is_file()
            paths.add(path)
        return paths

    full, lod = asset_paths(False), asset_paths(True)
    assert len(full) == len(lod)
    assert sum(map(_triangles, lod)) <= sum(map(_triangles, full)) / 50


@pytest.fixture
def make_world(tmp_path):
    def create(*obstacles, wall_x=None):
        grid = np.full((700, 850), 255, dtype=np.uint8)
        resolution = 0.05
        if wall_x is not None:
            column = round((wall_x + 2) / resolution)
            grid[320:480, column] = 0
        path = tmp_path / "map.pgm"
        Image.fromarray(grid[::-1]).save(path)
        path.with_suffix(".json").write_text(json.dumps({
            "resolution_m": resolution, "origin": [-2.0, -20.0, 0.0],
            "ground_plane": [0.0, 0.0, -0.2],
        }))
        return MapWorld(path, obstacles=obstacles)
    return create


def test_range_limits_and_azimuth_use_sensor_origin(make_world):
    near = DynamicObstacle("pedestrian", 0.9, 0)
    far = DynamicObstacle("pedestrian", 16, 0)
    rear = DynamicObstacle("pedestrian", -1, 0)
    world = make_world(near, far, rear)
    config = LidarConfig(azimuth_fov_deg=30, rays=61)
    pose = (0, 0, 0)
    assert simulate_livox_scan(world, pose, 0, config).shape == (0, 3)
    scan = simulate_livox_scan(world, pose, 0, replace(config, min_range_m=0.3))
    assert len(scan) > 0 and np.all(scan[:, 0] < 0.9)
    near.disappear_s = 1
    scan = simulate_livox_scan(world, pose, 1, replace(config, max_range_m=20))
    assert len(scan) > 0 and np.all(scan[:, 0] > 15)
    sx, sy, _ = sensor_origin(pose, world.ground_z(0, 0), config)
    assert np.all(np.hypot(scan[:, 0] - sx, scan[:, 1] - sy) <= 20)


@pytest.mark.parametrize("wall_x", [None, 3.0])
def test_nearer_footprint_shadows_taller_actor(make_world, wall_x):
    human = DynamicObstacle("pedestrian", 5, 0, vy=5)
    obstacles = [] if wall_x else [DynamicObstacle("temp_pallet", 3, 0, width_m=2)]
    world = make_world(*obstacles, human, wall_x=wall_x)
    pose, config = (0, 0, 0), LidarConfig()
    occluded = simulate_livox_scan(world, pose, 0, config)
    assert len(occluded) and np.all(occluded[:, 0] < 4)
    world.obstacles.remove(human)
    np.testing.assert_array_equal(occluded, simulate_livox_scan(world, pose, 0, config))
    world.obstacles.append(human)
    emerged = simulate_livox_scan(world, pose, 2, config)
    assert np.any((emerged[:, 0] > 4.5) & (emerged[:, 1] > 9.5))


def test_vertical_rings_depend_on_height_and_tilt(make_world):
    world = make_world(DynamicObstacle("temp_pallet", 2.4, 0), DynamicObstacle("pedestrian", 4, 2))
    config = LidarConfig(num_rings=12)
    pose = (0, 0, 0)
    scan = simulate_livox_scan(world, pose, 0, config)
    floor = world.ground_z(0, 0)
    pallet, human = scan[scan[:, 0] < 3], scan[scan[:, 0] > 3]
    assert len(pallet) and pallet[:, 2].max() <= floor + 0.75 + 1e-6
    assert len(human) and floor + 1.55 <= human[:, 2].max() <= floor + 1.75
    sx, sy, sz = sensor_origin(pose, floor, config)
    azimuth = np.arctan2(scan[:, 1] - sy, scan[:, 0] - sx)
    elevation = np.arctan2(scan[:, 2] - sz, np.hypot(scan[:, 0] - sx, scan[:, 1] - sy))
    ring = np.degrees(elevation) + config.pitch_deg * np.cos(azimuth)
    expected = np.linspace(config.vertical_fov_min_deg, config.vertical_fov_max_deg, config.num_rings)
    assert np.all(np.min(np.abs(ring[:, None] - expected), axis=1) < 1e-4)


def test_noise_dropout_and_scan_budget(make_world):
    world = make_world(DynamicObstacle("r3_agv", 5, -0.5), wall_x=12)
    pose, config = (0, 0, 0), LidarConfig(max_range_m=20)
    clean = simulate_livox_scan(world, pose, 0, config)
    noisy = replace(config, range_noise_std_m=0.015)
    shifted = simulate_livox_scan(world, pose, 0, noisy)
    assert len(shifted) == len(clean) and not np.array_equal(shifted, clean)
    dropped = replace(noisy, far_dropout_rate=0.25)
    randomized = simulate_livox_scan(world, pose, 0, dropped)
    assert 0 < len(randomized) < len(clean)
    np.testing.assert_array_equal(randomized, simulate_livox_scan(world, pose, 0, dropped))
    rng = np.random.default_rng(config.seed)
    start = perf_counter()
    for _ in range(30):
        simulate_livox_scan(world, pose, 0, dropped, rng)
    assert (perf_counter() - start) / 30 < 0.025


def test_mount_ring_and_cloud_transforms_agree():
    settings = {"lidar": {"max_range_m": 20, "offset_y_m": 0.1}, "cases": [
        {"lidar": {"min_range_m": 0.65}}, {"lidar": {"max_range_m": 12}},
    ]}
    first, second = scenario_cases(settings)
    config = LidarConfig(**first["lidar"])
    assert (config.min_range_m, config.max_range_m, second["lidar"]["max_range_m"]) == (0.65, 20, 12)
    pose, floor, stamp = (1.0, 2.0, math.pi / 2), -0.2, Time()
    origin = sensor_origin(pose, floor, config)
    msg = sensor_pose(stamp, pose, floor, (0, 0), config).pose.pose
    assert origin == pytest.approx((0.9, 2.295, 0.721366))
    assert (msg.position.x, msg.position.y, msg.position.z) == origin
    world_points = np.array([[3, 4, 1.2], origin])
    _, raw = cloud_pair(world_points, stamp, pose, floor, config)
    q = msg.orientation
    mount_q = lidar_mount_transform(stamp, config).transform.rotation
    yaw = Rotation.from_euler("z", pose[2])
    mount = Rotation.from_quat([mount_q.x, mount_q.y, mount_q.z, mount_q.w])
    rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
    np.testing.assert_allclose(rotation.as_matrix(), (yaw * mount).as_matrix())
    reconstructed = rotation.apply(np.frombuffer(raw.data, dtype="<f4").reshape(-1, 3)) + origin
    np.testing.assert_allclose(reconstructed, world_points, atol=1e-6)
    rings = {shape.name: shape for shape in build_lidar_fov_markers(pose, floor, config)}
    assert rings["effective_range"].color == pytest.approx((0.88, 0.25, 0.96, 0.55))
    for name, radius in (("effective_range", 20), ("blind_zone", 0.65)):
        shape = rings[name]
        assert shape.position == pytest.approx((*origin[:2], floor + 0.06))
        assert shape.points[0] == shape.points[-1]
        np.testing.assert_allclose(np.linalg.norm(shape.points, axis=1), radius)
