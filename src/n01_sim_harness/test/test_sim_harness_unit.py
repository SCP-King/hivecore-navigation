import json
import math

import numpy as np
from PIL import Image
import pytest

from n01_sim_harness.kinematics_4ws import FourWSKinematics
from n01_sim_harness.map_world import DynamicObstacle, MapWorld
from n01_sim_harness.run_metrics import MotionMetrics


def make_world(tmp_path, obstacle=None):
    # World convention is bottom-left; the saved PGM is vertically flipped.
    grid = np.full((100, 100), 254, dtype=np.uint8)
    grid[:, 70] = 0
    grid[:5, :] = 205
    pgm = tmp_path / "map.pgm"
    Image.fromarray(np.flipud(grid)).save(pgm)
    (tmp_path / "map.json").write_text(json.dumps({
        "resolution_m": 0.1, "origin": [0.0, 0.0, 0.0],
        "ground_plane": [0.0, 0.0, -0.9]
    }))
    return MapWorld(pgm, obstacles=[] if obstacle is None else [obstacle])


def test_pgm_loading_and_coordinates(tmp_path):
    world = make_world(tmp_path)
    assert world.grid.shape == (100, 100)
    assert world.occupied[50, 70]
    assert world.unknown[2, 20]
    assert world.free[50, 20]
    x, y = world.cell_to_world(20, 50)
    ix, iy = world.world_to_cell(x, y)
    assert (ix, iy) == (20, 50)
    assert world.ground_z(x, y) == -0.9


def test_raycast_static_hit_accuracy(tmp_path):
    world = make_world(tmp_path)
    points = world.raycast(5.0, 5.0, rays=4, max_range=5.0, include_floor=False)
    # First ring begins with the +x ray's wall return at x=7.0.
    assert np.min(np.linalg.norm(points[:, :2] - [7.0, 5.0], axis=1)) <= 0.05
    assert points.dtype == np.float32
    assert np.allclose(np.unique(points[:, 2]), [-0.75, -0.25, 0.30], atol=1e-6)


def test_dynamic_obstacle_occludes_wall(tmp_path):
    pedestrian = DynamicObstacle("pedestrian", 6.0, 5.0)
    world = make_world(tmp_path, pedestrian)
    points = world.raycast(5.0, 5.0, rays=4, max_range=5.0, include_floor=False)
    assert np.min(np.linalg.norm(points[:, :2] - [5.75, 5.0], axis=1)) <= 0.06


def test_4ws_integration_lag_and_eccentricity():
    ideal = FourWSKinematics(steering_tau_s=0.0)
    lagged = FourWSKinematics(steering_tau_s=0.5)
    for _ in range(50):
        ideal.step(0.5, 0.5, 0.02)
        lagged.step(0.5, 0.5, 0.02)
    assert ideal.pose[0] > 0.4
    assert ideal.pose[2] > lagged.pose[2] > 0.0
    eccentric = FourWSKinematics(steering_tau_s=0.0, pivot_eccentricity_x_m=0.055)
    for _ in range(50):
        eccentric.step(0.0, 0.5, 0.02)
    assert np.linalg.norm(eccentric.pose[:2]) > 0.02
    assert math.isclose(eccentric.pose[2], 0.5, abs_tol=0.03)


def test_rectangle_static_dynamic_and_boundary(tmp_path):
    world = make_world(tmp_path, DynamicObstacle("agv", 4.0, 4.0))
    assert world.check_robot_state(6.5, 5.0, 0.0)[0]
    assert world.check_robot_state(4.0, 4.0, 0.0)[1]
    assert world.check_robot_state(2.0, 0.45, 0.0)[2]
    clear = world.check_robot_state(2.0, 7.0, 0.0)
    assert clear[:3] == (False, False, False)
    assert clear[3] > 1.0


def test_timed_pallet_activation(tmp_path):
    pallet = DynamicObstacle("temp_pallet", 3.0, 3.0, appear_s=2.0)
    world = make_world(tmp_path, pallet)
    assert not world.check_robot_state(3.0, 3.0, 0.0, elapsed_s=1.0)[1]
    assert world.check_robot_state(3.0, 3.0, 0.0, elapsed_s=2.1)[1]


def test_robot_y_trigger_starts_trajectory_and_cloud_at_threshold(tmp_path):
    pedestrian = DynamicObstacle.from_dict({
        "kind": "pedestrian", "x": 4.0, "y": 5.0, "vx": 0.5,
        "trigger_robot_y_min": 4.5, "max_travel_s": 5.0,
    })
    world = make_world(tmp_path, pedestrian)
    assert not world.update_triggers(2.0, 4.49, 100.0)
    before = world.raycast(2.0, 5.0, elapsed_s=100.0, rays=4, include_floor=False)
    assert before[0, 0] == pytest.approx(7.0, abs=0.05)
    assert world.update_triggers(2.0, 4.5, 101.0)
    assert pedestrian.triggered_at_s == 101.0
    assert pedestrian.pose_at(101.0) == (4.0, 5.0, 0.0)
    after = world.raycast(2.0, 5.0, elapsed_s=101.0, rays=4, include_floor=False)
    assert after[0, 0] == pytest.approx(3.75, abs=0.05)
    assert not world.update_triggers(2.0, 4.0, 104.0)
    assert pedestrian.pose_at(104.0) == (5.5, 5.0, 0.0)
    assert pedestrian.active(105.99)
    assert not pedestrian.active(106.0)
    assert pedestrian.pose_at(110.0) == (6.5, 5.0, 0.0)
    assert world.check_robot_state(2.0, 5.0, 0.0, 101.0).triggered_obstacle_nearby
    assert not world.check_robot_state(2.0, 5.0, 0.0, 104.0).triggered_obstacle_nearby


def test_custom_box_dimensions_used_for_cloud_and_contact(tmp_path):
    pallet = DynamicObstacle("temp_pallet", 4.0, 4.0, yaw=math.pi / 2,
                             length_m=4.6, width_m=0.4)
    assert pallet.dimensions == (4.6, 0.4)
    assert DynamicObstacle("agv", 0, 0, width_m=0.4).dimensions == (1.16, 0.4)
    world = make_world(tmp_path, pallet)
    points = world.raycast(4.0, 1.0, yaw=math.pi / 2, rays=4, include_floor=False)
    assert points[0, :2] == pytest.approx([4.0, 1.7], abs=0.05)
    assert world.check_robot_state(4.0, 2.0, 0.0).collision_dynamic
    assert not world.check_robot_state(4.8, 2.0, 0.0).collision_dynamic


def test_exact_footprint_surface_clearance(tmp_path):
    world = make_world(tmp_path, DynamicObstacle("agv", 4.0, 4.0))
    separated = world.check_robot_state(4.0, 5.0, 0.0)
    assert separated.min_dynamic_dist_m == pytest.approx(0.715)
    assert separated.dynamic_clearance_m == pytest.approx(0.43)
    assert separated.min_clearance_m == pytest.approx(0.43)
    assert not separated.collision_dynamic
    # Thin rectangle crosses the footprint even though neither shape contains a vertex.
    world.obstacles[:] = [DynamicObstacle("temp_pallet", 4.0, 4.0, yaw=math.pi / 2,
                                         length_m=2.0, width_m=0.02)]
    crossing = world.check_robot_state(4.0, 4.0, 0.0)
    assert crossing.collision_dynamic
    assert crossing.dynamic_clearance_m == 0.0
    world.obstacles[:] = [DynamicObstacle("pedestrian", 4.0, 4.0)]
    circle = world.check_robot_state(4.0, 5.0, 0.0)
    assert circle.min_dynamic_dist_m == pytest.approx(0.75)
    assert circle.dynamic_clearance_m == pytest.approx(0.465)


def test_cruise_accel_and_brake_decel_use_separate_step_peaks():
    motion = MotionMetrics()
    motion.update_speed(0.02, 0.02)
    motion.update_speed(0.10, 0.02)  # Previous speed is exactly the cruise threshold.
    assert motion.max_cruise_accel_mps2 == 0.0
    motion.update_speed(0.12, 0.02)
    motion.update_speed(0.12, 0.02)
    motion.update_speed(0.0, 0.02)
    assert motion.max_speed_mps == pytest.approx(0.12)
    assert motion.max_cruise_accel_mps2 == pytest.approx(1.0)
    assert motion.max_brake_decel_mps2 == pytest.approx(6.0)
    assert motion.max_accel_mps2 == pytest.approx(6.0)


def test_safe_hold_requires_continuous_stationarity_near_safe_block():
    motion = MotionMetrics()
    motion.update_hold(5.0, False, 0.0)
    assert motion.hold_started_s is None
    motion.update_hold(6.0, True, 0.0)
    motion.update_hold(16.0, True, 0.0)
    assert motion.safe_hold_s == 10.0
    motion.update_hold(17.0, True, 0.1)
    assert motion.safe_hold_s == 0.0
    motion.update_hold(18.0, True, 0.0)
    motion.update_hold(38.0, True, 0.0)
    assert motion.safe_hold_s == 20.0
    motion.update_hold(39.0, False, 0.0)
    assert motion.safe_hold_s == 0.0


def test_preset_until_first_motion():
    angles = [.45, .45, -.45, -.45]
    plant = FourWSKinematics(initial_steering=angles, steering_tau_s=.35)
    np.testing.assert_array_equal(plant.step(0, 0)[1], angles)
    plant.inverse = lambda *_: np.zeros(4)
    plant.step(.1, 0)
    np.testing.assert_allclose(plant.step(0, 0)[1], np.array(angles) * math.exp(-.04/.35))
    np.testing.assert_array_equal(FourWSKinematics().steering, np.zeros(4))
    for bad in ([0]*3, [math.nan]*4):
        with pytest.raises(ValueError):
            FourWSKinematics(initial_steering=bad)


def test_research_controller_opt_in(monkeypatch):
    from n01_sim_harness.sim_stack import controller_command
    monkeypatch.delenv("N01_RESEARCH_TELEMETRY", raising=False)
    default = controller_command("pilot")
    assert not any("research_telemetry" in arg for arg in default)
    monkeypatch.setenv("N01_RESEARCH_TELEMETRY", "1")
    assert controller_command("pilot") == default + ["-p", "research_telemetry_enabled:=true"]


def test_live_bounded_hull(tmp_path):
    from n01_live_navigation.robot_footprint import steering_hull, sweep_joints
    from n01_live_navigation.urdf_projection import RobotProjection
    from n01_sim_harness.urdf_assets import load_r2_urdf
    from n01_sim_harness.sim_footprint import joint_positions
    world = MapWorld(make_world(tmp_path).pgm_path, footprint_mode="urdf_exact")
    model = RobotProjection(load_r2_urdf())
    for angles in ([0.]*4, [.6, .5, -.6, -.5]):
        positions = joint_positions(angles)
        assert positions["fl_ankle_yaw"] == angles[0]
        expected = steering_hull(model, sweep_joints(model, positions), math.pi/4)
        hull = world.live_hull(angles)
        np.testing.assert_allclose(hull, expected, atol=1e-5)
        assert max(abs(hull[:, 1])) == pytest.approx(.2871, abs=1e-4)
        assert not world.check_robot_state(5, 5, 0, footprint_override=hull).collision_static
        assert world.check_robot_state(5, 5, 0, footprint_override=hull*6).collision_static
