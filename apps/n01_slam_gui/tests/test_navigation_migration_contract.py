"""Production ownership and session binding, without launching GUI or hardware."""
import ast,sys
from pathlib import Path
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from teach_routes import map_identity,waypoint,validate,SCHEMA
ROOT=Path(__file__).resolve().parents[3]


def test_routes_are_bound_to_the_pcd_and_sensor_geometry(tmp_path):
    geometry = tmp_path / 'geometry.json'
    geometry.write_text('{}')
    pcd = tmp_path / 'map.pcd'
    pcd.write_bytes(b'map')
    identity = map_identity(pcd, geometry)
    route = dict(schema=SCHEMA, name='A to B', map=identity,
                 points=[waypoint('A', 0, 0, 0, 0), waypoint('B', 1, 0, 0, 0)],
                 return_to_start=False)
    validate(route, identity)

    other_pcd = tmp_path / 'other.pcd'
    other_pcd.write_bytes(pcd.read_bytes())
    with pytest.raises(ValueError, match='地图'):
        validate(route, map_identity(other_pcd, geometry))
    geometry.write_text('{"version":2}')
    with pytest.raises(ValueError, match='地图'):
        validate(route, map_identity(pcd, geometry))


def test_production_launch_has_no_second_planner_or_shadow_follower():
    source=(ROOT/'src/n01_live_navigation/launch/live_scan.launch.py').read_text()
    assert 'executable="n01_shadow_path_follower"'not in source
    assert 'executable="n01_navigation_path"'not in source
    assert 'executable="n01_trajectory_display"'in source
    monitor=(ROOT/'src/n01_live_navigation/n01_live_navigation/trajectory_monitor.py').read_text()
    for forbidden in ('heading_search','maneuver_review','heading_candidate'):
        assert forbidden not in monitor
    assert 'NavigationTrajectory'in monitor


def test_gui_has_no_separate_rotation_process_or_motion_publisher():
    app = ROOT / 'apps/n01_slam_gui'
    source = (app / 'slam_lite_gui.py').read_text() + '\n' + (app / 'ros_bridge.py').read_text()
    tree = ast.parse(source)
    assert '_align_route_station'not in source and 'def start_rotation'not in source
    assert 'n01/navigation/execution_status'in source
    assert 'payload["goal_id"]'in source # command identity preserved across GUI queue
    for node in ast.walk(tree):
        if isinstance(node,ast.Call)and isinstance(node.func,ast.Attribute)and node.func.attr=='create_publisher':
            assert not(node.args and isinstance(node.args[0],ast.Name)and node.args[0].id=='Twist')
