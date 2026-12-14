import json
import math
from copy import deepcopy
from dataclasses import replace
from functools import lru_cache
from pathlib import Path
from subprocess import CompletedProcess
from unittest.mock import Mock, call
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET

import numpy as np
import open3d as o3d
import pytest
import yaml
from builtin_interfaces.msg import Time
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_msgs.msg import String

from n01_sim_harness import rviz_video_recorder, scene_3d_publisher
from n01_sim_harness.actor_markers import build_humanoid_markers
from n01_sim_harness.lidar_model import BODY_HEIGHT_M
from n01_sim_harness.rviz_video_recorder import Rviz3DRecorder, generate_rviz_config
from n01_sim_harness.scene_3d_publisher import R3_FOOTPRINT_HEIGHT_M, Scene3DPublisher
from n01_sim_harness.sim_sensors import body_transforms, odometry
from n01_sim_harness.urdf_assets import (
    build_r3_joint_positions, extract_movable_joints, load_r2_urdf, load_r3_urdf,
)


@pytest.mark.parametrize("load, mesh_count", [(load_r2_urdf, 17), (load_r3_urdf, 22)])
def test_cad_meshes_are_local_and_readable(load, mesh_count):
    xml = load()
    assert "package://" not in xml
    root = ET.fromstring(xml)
    meshes = {mesh.attrib["filename"] for mesh in root.iter("mesh")}
    assert len(meshes) == mesh_count
    for name in meshes:
        uri = urlsplit(name)
        path = Path(unquote(uri.path))
        assert uri.scheme == "file" and not uri.netloc
        assert path.suffix.lower() == ".stl"
        assert path.is_file(), path
    if load is load_r2_urdf:
        children = {joint.find("child").attrib["link"] for joint in root.findall("joint")}
        assert {link.attrib["name"] for link in root.findall("link")} - children == {"base_link"}


def _origin_transform(origin):
    transform = np.eye(4)
    if origin is not None:
        transform[:3, 3] = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        transform[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")).as_matrix()
    return transform


@pytest.mark.parametrize("load, root_height", [
    (load_r2_urdf, BODY_HEIGHT_M), (load_r3_urdf, R3_FOOTPRINT_HEIGHT_M),
], ids=["R2", "R3"])
def test_full_resolution_wheel_mesh_contacts_floor(load, root_height):
    robot = ET.fromstring(load(use_lod=False))
    parents = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
    root_frame = np.eye(4)
    root_frame[2, 3] = root_height
    # R2's published crouch and the R3 transport stance, both at rest.
    r2_positions = {"leg_pitch1": math.pi / 4, "leg_pitch2": -5 * math.pi / 12}

    @lru_cache(maxsize=None)
    def link_transform(name):
        joint = parents.get(name)
        if joint is None:
            return root_frame
        transform = _origin_transform(joint.find("origin"))
        if load is load_r2_urdf and joint.get("type") in ("revolute", "continuous"):
            joint_kind = joint.get("name").split("_", 1)[-1]
            angle = r2_positions.get(joint_kind, 0.0)
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            rotation = Rotation.from_rotvec(angle * axis / np.linalg.norm(axis)).as_matrix()
            transform[:3, :3] = transform[:3, :3] @ rotation
        return link_transform(joint.find("parent").get("link")) @ transform

    wheels = [link for link in robot.findall("link") if "wheel" in link.get("name").lower()]
    assert len(wheels) == 4
    for link in wheels:
        name = link.get("name")
        lowest = []
        for visual in link.findall("visual"):
            element = visual.find("geometry/mesh")
            if element is None:
                continue
            path = unquote(urlsplit(element.get("filename")).path)
            mesh = o3d.io.read_triangle_mesh(path)
            assert not mesh.is_empty(), path
            scale = np.eye(4)
            scale[np.arange(3), np.arange(3)] = np.fromstring(element.get("scale", "1 1 1"), sep=" ")
            mesh.transform(link_transform(name) @ _origin_transform(visual.find("origin")) @ scale)
            lowest.append(mesh.get_min_bound()[2])
        assert lowest, name
        assert abs(min(lowest)) <= 0.005, (name, min(lowest))


def test_body_transforms_project_footprint_to_floor():
    stamp = Time(sec=42, nanosec=17)
    floor_z = -0.92
    body = odometry(stamp, (2.0, 3.0, 0.4), "odom", floor_z, (0.0, 0.0))
    transforms = body_transforms(body)
    assert [(tf.header.frame_id, tf.child_frame_id) for tf in transforms] == [
        ("map", "odom"), ("odom", "base_link"), ("base_link", "base_footprint"),
    ]
    assert all(tf.header.stamp == stamp for tf in transforms)
    translation = transforms[-1].transform.translation
    assert (translation.x, translation.y, translation.z) == pytest.approx((0, 0, -BODY_HEIGHT_M))
    assert transforms[1].transform.translation.z + translation.z == pytest.approx(floor_z)
    rotation = transforms[-1].transform.rotation
    assert (rotation.x, rotation.y, rotation.z, rotation.w) == (0.0, 0.0, 0.0, 1.0)


def test_r3_driving_joints():
    names = extract_movable_joints(load_r3_urdf())
    wheel_names = {f"wheel_{corner}" for corner in ("fl", "fr", "rl", "rr")}
    assert wheel_names <= set(names)
    assert {"fl_leg_pitch1", "rr_ankle_yaw", "arm_joint_2", "arm_joint_7", "hand1_joint"} <= set(names)
    assert "base_footprint_to_base_link" not in names
    first = dict(zip(names, build_r3_joint_positions(names, 0.33)))
    second = dict(zip(names, build_r3_joint_positions(names, 0.66)))
    for wheel in wheel_names:
        assert first[wheel] == pytest.approx(3.0)
        assert second[wheel] == pytest.approx(6.0)
    assert first["fl_leg_pitch1"] == first["rr_ankle_yaw"] == 0.0
    assert first["arm_joint_2"] == second["arm_joint_2"] != 0.0
    assert build_r3_joint_positions(["wheel_fl"], 0.6, wheel_radius_m=0.2) == pytest.approx([3.0])


def test_humanoid_gait_uses_distance_and_actor_heading():
    def shapes(distance, speed, pose=(0.0, 0.0, 0.0)):
        return {s.name: s for s in build_humanoid_markers(pose, -0.92, distance, speed)}

    quarter = 1.15 / 4
    forward, backward = shapes(quarter, 0.5), shapes(3 * quarter, 0.5)
    neutral = shapes(quarter, 0.0)
    assert neutral == shapes(3 * quarter, 0.05)
    assert forward["vest"] == backward["vest"] == neutral["vest"]
    for limb in ("left_arm_upper", "right_arm_upper", "left_leg_upper", "right_leg_upper"):
        assert forward[limb].rotation[1] == pytest.approx(-backward[limb].rotation[1])
        assert forward[limb].rotation != neutral[limb].rotation
        assert forward[limb].position[0] != neutral[limb].position[0]
    assert forward["left_arm_upper"].rotation[1] == pytest.approx(-forward["right_arm_upper"].rotation[1])
    assert forward["left_leg_upper"].rotation[1] * forward["left_arm_upper"].rotation[1] < 0
    turned = shapes(quarter, 0.5, (3.0, 4.0, 1.5707963267948966))
    x, y, z = forward["left_arm_lower"].position
    assert turned["left_arm_lower"].position == pytest.approx((3.0 - y, 4.0 + x, z))
    assert forward["badge"].text == "Human"


def test_humanoid_ppe_palettes_cycle_and_preserve_default():
    args = ((0.0, 0.0, 0.0), -0.92, 0.3, 0.5)
    variants = [{shape.name: shape for shape in build_humanoid_markers(*args, variant=i)}
                for i in range(4)]
    default = {shape.name: shape for shape in build_humanoid_markers(*args)}
    assert variants[0] == default
    assert default["vest"].color == (0.76, 0.94, 0.13, 1.0)
    assert default["helmet"].color == (1.0, 0.69, 0.05, 1.0)
    assert len({outfit["vest"].color for outfit in variants}) == 4
    helmets = [outfit["helmet"].color for outfit in variants]
    assert len(set(helmets)) == 3 and helmets[0] == helmets[2]
    for outfit in variants:
        assert outfit["helmet_brim"].color == outfit["helmet"].color
        for name in ("vest", "helmet", "helmet_brim"):
            outfit[name] = replace(outfit[name], color=default[name].color)
        assert outfit == default
    assert build_humanoid_markers(*args, variant=4) == list(default.values())


def test_planning_grid_relay_tracks_floor_height(tmp_path, monkeypatch):
    publishers = {}
    subscriptions = {}

    def create_publisher(self, message_type, topic, qos):
        publisher = Mock()
        publishers[topic] = (message_type, qos)
        return publisher

    def create_subscription(self, message_type, topic, callback, qos):
        subscriptions[topic] = (message_type, callback, qos)

    clock = Mock()
    clock.now.return_value.to_msg.return_value = Time()
    monkeypatch.setattr(Node, "__init__", Mock())
    monkeypatch.setattr(Node, "create_publisher", create_publisher)
    monkeypatch.setattr(Node, "create_subscription", create_subscription)
    monkeypatch.setattr(Node, "get_clock", lambda self: clock)
    monkeypatch.setattr(scene_3d_publisher, "TransformBroadcaster", Mock())
    node = Scene3DPublisher()
    outgoing_type, outgoing_qos = publishers["/sim/planning_grid_floor"]
    incoming_type, on_grid, incoming_qos = subscriptions["/grid_map/planning_grid"]
    assert incoming_type is outgoing_type is OccupancyGrid
    assert on_grid == node._on_planning_grid
    for qos in (incoming_qos, outgoing_qos):
        assert qos.depth == 1
        assert qos.reliability == ReliabilityPolicy.RELIABLE
        assert qos.durability == DurabilityPolicy.TRANSIENT_LOCAL

    publish = node.planning_map_pub.publish
    first_grid = OccupancyGrid(data=[-1, 0])
    latest_grid = OccupancyGrid(data=[-1, 100])
    latest_grid.header.frame_id = "map"
    latest_grid.header.stamp.sec = 12
    latest_grid.info.width = 2
    latest_grid.info.height = 1
    latest_grid.info.origin.position.x = 3.0
    on_grid(first_grid)
    on_grid(latest_grid)
    assert publish.call_count == 2
    initial_relay = publish.call_args.args[0]
    assert initial_relay.info.origin.position.z == pytest.approx(0.015)

    manifest = tmp_path / "scene.json"
    manifest.write_text(json.dumps({"floor_z": -0.92, "bounds_xy": [0, 0, 4, 4]}))
    state = {"scene_3d_path": str(manifest), "pose": [0, 0, 0]}
    node._update(String(data=json.dumps(state)))
    assert publish.call_count == 3
    expected = deepcopy(latest_grid)
    expected.info.origin.position.z = -0.92 + 0.015
    relay = publish.call_args.args[0]
    assert relay.info.origin.position.z == pytest.approx(-0.92 + 0.015)
    assert relay == expected
    node._update(String(data=json.dumps(state)))
    assert publish.call_count == 3

    state["floor_z"] = -0.80
    node._update(String(data=json.dumps(state)))
    assert publish.call_count == 4
    assert publish.call_args.args[0].info.origin.position.z == pytest.approx(-0.80 + 0.015)
    assert initial_relay.info.origin.position.z == pytest.approx(0.015)
    assert latest_grid.info.origin.position.z == 0.0

    on_grid(first_grid)
    assert publish.call_count == 5
    relay = publish.call_args.args[0]
    assert relay.info.origin.position.z == pytest.approx(-0.80 + 0.015)
    assert relay.data == first_grid.data


def test_rviz_configuration(tmp_path):
    names = ["r3_trunk_oncoming", "r3_crossroad_patrol"]
    path = generate_rviz_config(names, tmp_path / "test.rviz")
    config = yaml.safe_load(path.read_text())
    assert config["Window Geometry"] == {"Width": 1280, "Height": 720, "X": 0, "Y": 32}
    view = config["Visualization Manager"]
    assert view["Global Options"]["Fixed Frame"] == "map"
    assert view["Global Options"]["Frame Rate"] == 25
    displays = view["Displays"]
    robots = [display for display in displays if display["Class"].endswith("/RobotModel")]
    assert [(d["Description Topic"]["Value"], d["TF Prefix"]) for d in robots] == [
        ("/robot_description", ""), *((f"/{name}/robot_description", name) for name in names),
    ]
    assert {d["Topic"]["Value"] for d in displays if d["Class"].endswith("/MarkerArray")} == {
        "/sim/factory_3d", "/sim/humans_3d", "/sim/pallets_3d", "/sim/lidar_fov_3d",
        "/n01/live_navigation/dynamic_obstacle_tracks",
    }
    live_map = next(d for d in displays if d["Name"] == "Live planning map")
    assert (live_map["Class"], live_map["Topic"]["Value"], live_map["Color Scheme"]) == (
        "rviz_default_plugins/Map", "/sim/planning_grid_floor", "costmap",
    )
    assert live_map["Topic"]["Durability Policy"] == "Transient Local"
    assert live_map["Alpha"] == 0.35 and live_map["Draw Behind"] is False
    tracks = next(d for d in displays if d["Name"] == "Dynamic tracks")
    assert (tracks["Class"], tracks["Topic"]["Value"]) == (
        "rviz_default_plugins/MarkerArray", "/n01/live_navigation/dynamic_obstacle_tracks",
    )
    paths = {d["Topic"]["Value"]: d["Topic"] for d in displays if d["Class"].endswith("/Path")}
    assert set(paths) == {"/planning/global_path", "/n01/navigation/path"}
    assert {(topic["Reliability Policy"], topic["Durability Policy"]) for topic in paths.values()} == {
        ("Reliable", "Transient Local"),
    }
    cloud = next(d for d in displays if d["Class"].endswith("/PointCloud2"))
    assert (cloud["Topic"]["Value"], cloud["Size (Pixels)"], cloud["Alpha"]) == ("/cloud", 3, 0.75)
    camera = view["Views"]["Current"]
    assert camera["Class"].endswith("/ThirdPersonFollower")
    assert camera["Target Frame"] == "base_link"
    assert (camera["Distance"], camera["Pitch"], camera["Yaw"]) == pytest.approx((15.5, 0.58, 2.65))
    assert camera["Focal Point"] == {"X": 1.8, "Y": 0.0, "Z": 0.4}


@pytest.mark.parametrize("display_size, window_geometry, target_size, region", [
    ((1560, 720), "X=-8\nY=91\nWIDTH=1281\nHEIGHT=701\n", (1280, 640), (0, 91, 1280, 628)),
    ((1001, 721), "X=999\nY=999\nWIDTH=1500\nHEIGHT=920\n", (960, 640), (681, 481, 320, 240)),
    ((1560, 720), "X=27\nY=50\nWIDTH=invalid\nHEIGHT=719\n", (1280, 640), (0, 32, 1280, 640)),
])
def test_rviz_recorder_captures_display_region(
    tmp_path, monkeypatch, display_size, window_geometry, target_size, region,
):
    disp_w, disp_h = display_size
    target_w, target_h = target_size
    recorder = Rviz3DRecorder([], tmp_path / "test.mp4", env={"DISPLAY": ":0"},
                             start_ego_publisher=False)
    process = Mock(pid=42)
    process.poll.return_value = 0
    start = Mock(return_value=process)
    monkeypatch.setattr(recorder.processes, "start", start)
    monkeypatch.setattr(recorder, "_wait_for_capture", Mock())
    commands = Mock()
    commands.xdotool.side_effect = [
        CompletedProcess([], 0, f"{disp_w} {disp_h}\n"),
        CompletedProcess([], 0, "123\n"),
        CompletedProcess([], 1),
        CompletedProcess([], 0),
        CompletedProcess([], 0),
        CompletedProcess([], 0, "WINDOW=123\n" + window_geometry),
    ]
    monkeypatch.setattr(recorder, "_xdotool", commands.xdotool)
    monkeypatch.setattr(rviz_video_recorder.time, "sleep", commands.sleep)

    with recorder:
        ffmpeg_name, ffmpeg = start.call_args.args
        assert ffmpeg_name == "ffmpeg"
        assert ffmpeg[ffmpeg.index("-framerate") + 1] == "20"
        assert "-window_id" not in ffmpeg
        display, offset = ffmpeg[ffmpeg.index("-i") + 1].split("+")
        x, y = map(int, offset.split(","))
        width, height = map(int, ffmpeg[ffmpeg.index("-video_size") + 1].split("x"))
        assert display == ":0"
        assert (x, y, width, height) == region
        assert width % 2 == height % 2 == 0
        assert 0 <= x < x + width <= disp_w
        assert 0 <= y < y + height <= disp_h
        assert ffmpeg[ffmpeg.index("-preset") + 1] == "ultrafast"
        assert ffmpeg[ffmpeg.index("-crf") + 1] == "23"
        config = yaml.safe_load((tmp_path / "test.rviz").read_text())
        assert config["Window Geometry"] == {"Width": target_w, "Height": target_h, "X": 0, "Y": 32}
        assert commands.mock_calls == [
            call.xdotool("getdisplaygeometry"),
            call.xdotool("search", "--onlyvisible", "--all", "--pid", "42", "--name", "RViz", check=False),
            call.xdotool("windowmove", "123", "0", "32", check=False),
            call.xdotool("windowsize", "123", str(target_w), str(target_h), check=False),
            call.xdotool("windowraise", "123", check=False),
            call.sleep(0.5),
            call.xdotool("getwindowgeometry", "--shell", "123", check=False),
        ]
