"""Translate simulation snapshots and a map manifest into ROS visualization."""
import json
from copy import deepcopy
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .actor_markers import build_humanoid_markers, build_lidar_fov_markers, build_pallet_markers
from .factory_markers import build_factory_markers
from .lidar_model import LidarConfig
from .scene_geometry import label, orientation
from .urdf_assets import build_r3_joint_positions, extract_movable_joints, load_r3_urdf

_MARKER_TYPES = {"cube": Marker.CUBE, "sphere": Marker.SPHERE, "cylinder": Marker.CYLINDER,
                 "text": Marker.TEXT_VIEW_FACING, "line_strip": Marker.LINE_STRIP}
_LIVE_LIFETIME = Duration(seconds=2.5).to_msg()
R3_FOOTPRINT_HEIGHT_M = 0.374


def _markers(namespace, shapes, stamp, *, live=False):
    markers = []
    for index, shape in enumerate(shapes):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = stamp
        marker.ns = namespace
        marker.id = index
        marker.type = _MARKER_TYPES[shape.kind]
        marker.action = Marker.ADD
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, shape.position)
        rotation = marker.pose.orientation
        rotation.x, rotation.y, rotation.z, rotation.w = shape.rotation
        marker.scale.x, marker.scale.y, marker.scale.z = map(float, shape.scale)
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = shape.color
        marker.text = shape.text
        if shape.points:
            marker.points = [Point(x=x, y=y, z=z) for x, y, z in shape.points]
        if live:
            marker.lifetime = _LIVE_LIFETIME
        markers.append(marker)
    return markers


class Scene3DPublisher(Node):
    def __init__(self):
        super().__init__("n01_sim_scene_3d")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.factory_pub = self.create_publisher(MarkerArray, "/sim/factory_3d", latched)
        self.humans_pub = self.create_publisher(MarkerArray, "/sim/humans_3d", 10)
        self.pallets_pub = self.create_publisher(MarkerArray, "/sim/pallets_3d", 10)
        self.lidar_fov_pub = self.create_publisher(MarkerArray, "/sim/lidar_fov_3d", 10)
        self.planning_map_pub = self.create_publisher(OccupancyGrid, "/sim/planning_grid_floor", latched)
        self.tf = TransformBroadcaster(self)
        self.joint_publishers = {}
        self.r3_joints = None
        self.scene_path = None
        self.floor_z = 0.0
        self._scene_floor_z = 0.0
        self._latest_planning_grid = None
        self.create_subscription(OccupancyGrid, "/grid_map/planning_grid", self._on_planning_grid, latched)
        self.create_subscription(String, "/sim/world_state", self._update, 10)

    def _on_planning_grid(self, msg: OccupancyGrid):
        self._latest_planning_grid = msg
        self._publish_planning_grid()

    def _publish_planning_grid(self):
        grid = deepcopy(self._latest_planning_grid)
        grid.info.origin.position.z = self.floor_z + 0.015
        self.planning_map_pub.publish(grid)

    def _publish_factory(self, manifest_path, stamp):
        if manifest_path == self.scene_path:
            return
        shapes = []
        floor = 0.0
        if manifest_path:
            scene = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
            shapes = build_factory_markers(scene)
            floor = float(scene["floor_z"])
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = "map"
        clear.header.stamp = stamp
        self.factory_pub.publish(MarkerArray(markers=[clear, *_markers("factory", shapes, stamp)]))
        self.scene_path = manifest_path
        self._scene_floor_z = floor

    def _publish_r3(self, name, pose, floor, distance, stamp):
        if self.r3_joints is None:
            self.r3_joints = extract_movable_joints(load_r3_urdf(use_lod=False))
        if name not in self.joint_publishers:
            self.joint_publishers[name] = self.create_publisher(JointState, f"/{name}/joint_states", 10)
        joints = JointState(name=self.r3_joints, position=build_r3_joint_positions(self.r3_joints, distance))
        joints.header.stamp = stamp
        self.joint_publishers[name].publish(joints)

        x, y, yaw = pose
        transform = TransformStamped(child_frame_id=f"{name}/base_footprint")
        transform.header.frame_id = "map"
        transform.header.stamp = stamp
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = float(x), float(y), floor + R3_FOOTPRINT_HEIGHT_M
        rotation = transform.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = orientation(yaw)
        self.tf.sendTransform(transform)

    def _update(self, message):
        state = json.loads(message.data)
        stamp = self.get_clock().now().to_msg()
        self._publish_factory(state.get("scene_3d_path"), stamp)
        ego_x, ego_y, _ = state["pose"]
        floor = float(state.get("floor_z", self._scene_floor_z))
        if floor != self.floor_z:
            self.floor_z = floor
            if self._latest_planning_grid is not None:
                self._publish_planning_grid()
        lidar = LidarConfig(**state.get("lidar_config", {}))
        rings = build_lidar_fov_markers(state["pose"], floor, lidar)
        self.lidar_fov_pub.publish(MarkerArray(markers=_markers("lidar_fov", rings, stamp, live=True)))
        humans = []
        ego_badge = label("badge", "R2 Ego", (ego_x, ego_y, floor + 1.38), 0.38,
                          color=(0.05, 1.0, 1.0, 1.0))
        pallets = _markers("ego", [ego_badge], stamp, live=True)
        human_idx = -1
        for actor in state.get("dynamic_obstacles", []):
            kind, model = actor.get("kind"), actor.get("urdf_model")
            is_human = model == "human_3d" or kind == "pedestrian"
            # Count hidden pedestrians so trigger events cannot change another worker's outfit.
            if is_human:
                human_idx += 1
            if not actor.get("active", True):
                continue
            name, pose = actor["name"], actor["pose"]
            ground = float(actor.get("floor_z", floor))
            distance = actor.get("distance_travelled_m", 0.0)
            if is_human:
                shapes = build_humanoid_markers(
                    pose, ground, distance, actor.get("speed_mps", 0.0), variant=human_idx,
                    yielding=actor.get("yielding", False),
                )
                humans.extend(_markers(f"human/{name}", shapes, stamp, live=True))
            if kind == "temp_pallet":
                shapes = build_pallet_markers(pose, ground, actor["length_m"], actor["width_m"])
                pallets.extend(_markers(f"pallet/{name}", shapes, stamp, live=True))
            if model == "r3":
                self._publish_r3(name, pose, ground, distance, stamp)
                badge = label("badge", "R3 AGV", (pose[0], pose[1], ground + 2.15), 0.38,
                              color=(0.70, 1.0, 0.10, 1.0))
                pallets.extend(_markers(f"r3/{name}", [badge], stamp, live=True))
        self.humans_pub.publish(MarkerArray(markers=humans))
        self.pallets_pub.publish(MarkerArray(markers=pallets))


def main(args=None):
    rclpy.init(args=args)
    node = Scene3DPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
