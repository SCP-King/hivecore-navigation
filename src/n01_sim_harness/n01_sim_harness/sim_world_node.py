"""Synthetic sensors and 4WS plant for the unmodified N-01 ROS 2 nodes."""
from __future__ import annotations

import json
import base64
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String, UInt8
from tf2_ros import StaticTransformBroadcaster

from .kinematics_4ws import DEFAULT_LOCALIZATION_JITTER_TAU_S, FourWSKinematics
from .lidar_model import LidarConfig, simulate_livox_scan
from .map_world import DynamicObstacle, MapWorld
from .sim_sensors import ScanPublisher, lidar_mount_transform
from .urdf_assets import load_r2_urdf
from .vehicle_publisher import VehiclePublisher
from .world_telemetry import WorldTelemetry


class SimWorldNode(Node):
    def __init__(self):
        super().__init__("n01_sim_world")
        defaults = {
            "pgm_path": "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248/mapping_lite_20261203_124615_248.pgm",
            "metadata_path": "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248/mapping_lite_20261203_124615_248.json",
            "footprint_path": "/home/demo/lyy/hivecore-navigation/config/n01_latest_footprint.json",
            "case_json_b64": "e30=", "mission_json": "", "steering_tau_s": 0.08,
            "pivot_eccentricity_x_m": 0.055, "drift_std_m": 0.0,
            "rays": 360, "max_range_m": 15.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        get = lambda n: self.get_parameter(n).value
        self.case = json.loads(base64.b64decode(str(get("case_json_b64"))).decode("utf-8"))
        obstacles = [DynamicObstacle.from_dict(v) for v in self.case.get("dynamic_obstacles", [])]
        self.world = MapWorld(get("pgm_path"), get("metadata_path"), get("footprint_path"), obstacles,
                              footprint_mode=self.case.get("footprint_mode", "json"))
        manifest = self.world.metadata.get("scene_3d_path")
        self.scene_3d_path = (
            str((self.world.metadata_path.resolve().parent / manifest).resolve()) if manifest else None
        )
        start_pose = self.case.get("start", [0.0, 0.0, 0.0])
        self.plant = FourWSKinematics(*start_pose[:3],
            steering_tau_s=self.case.get("steering_tau_s", get("steering_tau_s")),
            signed_fk=self.case.get("signed_fk", False),
            omega_max=self.case.get("omega_max", 1.57),
            initial_steering=self.case.get("initial_steering"),
            pivot_eccentricity_x_m=get("pivot_eccentricity_x_m"),
            drift_std_m=get("drift_std_m"), seed=int(self.case.get("seed", 1)),
            localization_jitter_std_m=self.case.get("drift_std_m", 0.0),
            localization_jitter_tau_s=self.case.get(
                "localization_jitter_tau_s", DEFAULT_LOCALIZATION_JITTER_TAU_S))
        lidar_values = {"rays": int(get("rays")), "max_range_m": float(get("max_range_m"))}
        self.lidar = LidarConfig(**(lidar_values | self.case.get("lidar", {})))
        self.lidar_rng = np.random.default_rng(self.lidar.seed)
        self.lidar_config = {name: getattr(self.lidar, name) for name in
                             ("min_range_m", "max_range_m", "offset_x_m", "offset_y_m")}
        self.command = np.zeros(2)
        self.last_step = time.monotonic()
        self.mission_id = ""
        self.telemetry = WorldTelemetry(start_pose)
        self.add_on_set_parameters_callback(self._on_parameters)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.vehicle = VehiclePublisher(self)
        self.scan = ScanPublisher(self, self.lidar)
        self.dec_pub = self.create_publisher(UInt8, "/chassis_dec_stop/state", latched)
        self.estop_pub = self.create_publisher(Bool, "/estop", latched)
        self.description_pub = self.create_publisher(String, "/robot_description", latched)
        self.world_pub = self.create_publisher(String, "/sim/world_state", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self.description = load_r2_urdf()
        self._publish_static_contracts()
        self.create_timer(0.02, self.step)
        self.create_timer(0.10, self.publish_cloud_and_world)
        self.get_logger().info("simulation world ready; all outputs use wall-clock ROS time")

    def _on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name != "mission_json":
                continue
            try:
                mission = json.loads(parameter.value)
                mission_id = mission["id"]
                if not isinstance(mission_id, str) or not mission_id:
                    raise ValueError("mission id must be a nonempty string")
                obstacles = [DynamicObstacle.from_dict(item) for item in mission["dynamic_obstacles"]]
                for obstacle in obstacles:
                    length, width = obstacle.dimensions
                    if not (math.isfinite(length) and math.isfinite(width) and min(length, width) > 0):
                        raise ValueError("obstacle dimensions must be finite and positive")
            except (TypeError, KeyError, ValueError, AttributeError) as exc:
                return SetParametersResult(successful=False, reason=str(exc))
            self.world.obstacles[:] = obstacles
            self.mission_id = mission_id
            self.telemetry = WorldTelemetry(self.plant.pose.copy())
        return SetParametersResult(successful=True)

    def _publish_static_contracts(self):
        self.description_pub.publish(String(data=self.description))
        self.dec_pub.publish(UInt8(data=0))
        self.estop_pub.publish(Bool(data=False))
        stamp = self.get_clock().now().to_msg()
        self.static_tf.sendTransform(lidar_mount_transform(stamp, self.lidar))

    def on_cmd(self, msg):
        self.command[:] = (float(msg.linear.x), float(msg.angular.z))

    def step(self):
        now_mono = time.monotonic()
        dt = min(0.05, max(0.001, now_mono - self.last_step))
        self.last_step = now_mono
        pose, steering = self.plant.step(*self.command, dt)
        speed = abs(float(self.plant.last_twist[0]))
        yaw_rate = float(self.plant.last_twist[1])
        elapsed = now_mono - self.telemetry.started
        activated = self.world.update_triggers(pose[0], pose[1], elapsed, dt=dt)
        if self.world.footprint_mode == "urdf_exact":
            self.world.footprint = self.world.live_hull(steering)
        state = self.world.check_robot_state(*pose, elapsed_s=elapsed,
                                             footprint_override=self.world.footprint)
        new_collision = self.telemetry.record(now_mono, dt, pose, speed, yaw_rate, state)
        stamp = self.get_clock().now().to_msg()
        localized = self.plant.localization_pose()
        self.vehicle.publish(stamp, pose, localized, self.world.ground_z,
                             steering, self.plant.last_twist,
                             steer_rates=self.plant.steering_rates,
                             drive_rates=self.plant.drive_rates)
        self.dec_pub.publish(UInt8(data=0))
        self.estop_pub.publish(Bool(data=False))
        if activated:
            self.publish_cloud_and_world()
        elif new_collision:
            self.publish_world()

    def publish_cloud_and_world(self):
        pose = self.plant.pose
        points = simulate_livox_scan(self.world, pose, self.telemetry.elapsed, self.lidar, self.lidar_rng)
        stamp = self.get_clock().now().to_msg()

        self.scan.publish(points, stamp, pose, self.world.ground_z(*pose[:2]),
                          self.plant.last_twist, self.world.ground_plane)
        self.publish_world()

    def publish_world(self):
        if self.telemetry.robot_state is not None:
            state = self.telemetry.snapshot(self.world, self.plant.pose, self.plant.last_twist[1],
                                            self.mission_id, self.scene_3d_path, self.lidar_config)
            state.update(gt_half_width_m=float(np.max(np.abs(self.world.footprint[:, 1]))),
                         gt_footprint_mode=self.world.footprint_mode)
            self.world_pub.publish(String(data=json.dumps(state, sort_keys=True)))


def main(args=None):
    if os.environ.get("ROS_DOMAIN_ID") != "216" or os.environ.get("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
        raise RuntimeError("sim_world_node requires ROS_DOMAIN_ID=216 and rmw_fastrtps_cpp")
    rclpy.init(args=args)
    node = SimWorldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
