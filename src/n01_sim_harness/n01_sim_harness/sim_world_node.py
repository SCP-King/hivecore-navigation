"""Synthetic sensors and 4WS plant for the unmodified N-01 ROS 2 nodes."""
from __future__ import annotations

import json
import base64
import math
import os
import struct
import subprocess
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import JointState, PointCloud2, PointField
from std_msgs.msg import Bool, String, UInt8
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .kinematics_4ws import FourWSKinematics
from .map_world import DynamicObstacle, MapWorld
from .run_metrics import MotionMetrics


def _quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def _cloud(points, stamp, frame="map"):
    points = np.ascontiguousarray(points, dtype="<f4")
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.height = 1
    msg.width = len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(("x", "y", "z"))]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * msg.width
    msg.is_dense = True
    msg.data = points.tobytes()
    return msg


class SimWorldNode(Node):
    CHASSIS_PARAMETERS = {
        "chassis.wheel_radius": 0.095,
        "chassis.wheel_base_x": 0.56,
        "chassis.wheel_base_y": 0.27,
        "chassis.delta_y": 0.085,
        "chassis.max_linear_speed": 2.0,
        "chassis.spin_v_threshold": 0.01,
        "chassis.steer.yaw_soft_limit_rad": math.pi,
        "chassis.steer.near_zero_bias": 1.0,
        "chassis.steer.max_speed": 1.57,
        "chassis.drive.max_speed": 20.0,
        "chassis.omega_per_linear": 1.25,
    }

    def __init__(self):
        super().__init__("n01_sim_world")
        defaults = {
            "pgm_path": "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248.pgm",
            "metadata_path": "/home/demo/lyy/slam_data/occupancy_grid_maps/mapping_lite_20261203_124615_248.json",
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
        self.world = MapWorld(get("pgm_path"), get("metadata_path"), get("footprint_path"), obstacles)
        self.start_pose = self.case.get("start", [0.0, 0.0, 0.0])
        self.plant = FourWSKinematics(*self.start_pose[:3], steering_tau_s=get("steering_tau_s"),
            pivot_eccentricity_x_m=get("pivot_eccentricity_x_m"),
            drift_std_m=get("drift_std_m"), seed=int(self.case.get("seed", 1)))
        self.rays = int(get("rays"))
        self.max_range = float(get("max_range_m"))
        self.command = np.zeros(2)
        self.last_step = time.monotonic()
        self.mission_id = ""
        self._reset_mission_metrics()
        self.add_on_set_parameters_callback(self._on_parameters)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.body_pub = self.create_publisher(Odometry, "/body_pose", qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.localization_pub = self.create_publisher(
            Odometry, "/n01/localization/pose", qos_profile_sensor_data)
        self.localization_status_pub = self.create_publisher(
            DiagnosticArray, "/n01/localization/status", qos_profile_sensor_data)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", qos_profile_sensor_data)
        self.sensor_pose_pub = self.create_publisher(
            Odometry, "/sensor_pose", qos_profile_sensor_data)
        self.scan_body_pose_pub = self.create_publisher(
            Odometry, "/n01/live_navigation/scan_body_pose", qos_profile_sensor_data)
        self.cloud_pub = self.create_publisher(PointCloud2, "/cloud", qos_profile_sensor_data)
        self.raw_lidar_pub = self.create_publisher(
            PointCloud2, "/livox/lidar", qos_profile_sensor_data)
        self.ground_status_pub = self.create_publisher(
            String, "/n01/ground_reference/status", 10)
        self.bridge_pub = self.create_publisher(String, "/n01/live_navigation/readiness", 10)
        self.dec_pub = self.create_publisher(UInt8, "/chassis_dec_stop/state", latched)
        self.estop_pub = self.create_publisher(Bool, "/estop", latched)
        self.description_pub = self.create_publisher(String, "/robot_description", latched)
        self.world_pub = self.create_publisher(String, "/sim/world_state", 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_service(GetParameters, "/chassis_controller/get_parameters",
                            self.on_chassis_parameters)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.description = self._robot_description()
        self._publish_static_contracts()
        self.create_timer(0.02, self.step)
        self.create_timer(0.10, self.publish_cloud_and_world)
        self.get_logger().info("simulation world ready; all outputs use wall-clock ROS time")

    def _reset_mission_metrics(self):
        self.started = time.monotonic()
        self.motion = MotionMetrics()
        self.acceleration = 0.0
        self.collision_events = 0
        self.boundary_ticks = 0
        self.last_collision = False
        self.min_clearance = float("inf")
        self.min_dynamic_dist = float("inf")
        self.min_dynamic_clearance = float("inf")
        self.dynamic_interaction_confirmed = False
        self.robot_state = None
        self.elapsed = 0.0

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
            self.start_pose = self.plant.pose.copy()
            self._reset_mission_metrics()
        return SetParametersResult(successful=True)

    def _robot_description(self):
        prefix = "/opt/hivecore/hive2-motion/07ee3d0/install"
        xacro = prefix + "/share/hive2_description/urdf/hive2.urdf.xacro"
        env = os.environ.copy()
        env["AMENT_PREFIX_PATH"] = prefix + ":" + env.get("AMENT_PREFIX_PATH", "")
        try:
            result = subprocess.run(["xacro", xacro], check=True, capture_output=True,
                                    text=True, timeout=20, env=env)
            return result.stdout
        except (OSError, subprocess.SubprocessError) as exc:
            # Audited latest-footprint bounding box: conservative and dependency-free.
            self.get_logger().warning("vendor xacro unavailable; using audited footprint box: %s" % exc)
            return ("<robot name='hive2_sim'><link name='base_link'><collision>"
                    "<origin xyz='-0.0853 0 0'/><geometry><box size='0.9907 0.6851 0.9'/>"
                    "</geometry></collision></link></robot>")

    def _publish_static_contracts(self):
        self.description_pub.publish(String(data=self.description))
        self.dec_pub.publish(UInt8(data=0))
        self.estop_pub.publish(Bool(data=False))
        stamp = self.get_clock().now().to_msg()
        lidar = TransformStamped()
        lidar.header.stamp = stamp
        lidar.header.frame_id = "base_link"
        lidar.child_frame_id = "lidar_link"
        lidar.transform.translation.z = 0.146
        lidar.transform.rotation.w = 1.0
        self.static_tf.sendTransform(lidar)

    def on_cmd(self, msg):
        self.command[:] = (float(msg.linear.x), float(msg.angular.z))

    def on_chassis_parameters(self, request, response):
        """Expose the simulated plant's verified Hive2 geometry contract."""
        response.values = [ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE,
            double_value=float(self.CHASSIS_PARAMETERS[name]))
            for name in request.names]
        return response

    def _odometry(self, stamp, pose, parent, world_velocity: bool = False):
        x, y, yaw = pose
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = parent
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(self.world.ground_z(x, y) + 0.775)
        q = _quaternion(yaw)
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = q[:2]
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q[2:]
        v_body = float(self.plant.last_twist[0])
        if world_velocity:
            # Match live_scan_bridge.py /body_pose contract (map-frame d(xyz)/dt).
            msg.twist.twist.linear.x = v_body * math.cos(yaw)
            msg.twist.twist.linear.y = v_body * math.sin(yaw)
        else:
            msg.twist.twist.linear.x = v_body
        msg.twist.twist.angular.z = float(self.plant.last_twist[1])
        return msg

    def step(self):
        now_mono = time.monotonic()
        dt = min(0.05, max(0.001, now_mono - self.last_step))
        self.last_step = now_mono
        pose, steering = self.plant.step(*self.command, dt)
        speed = abs(float(self.plant.last_twist[0]))
        yaw_rate = float(self.plant.last_twist[1])
        self.elapsed = now_mono - self.started
        activated = self.world.update_triggers(pose[0], pose[1], self.elapsed)
        state = self.world.check_robot_state(*pose, elapsed_s=self.elapsed)
        self.robot_state = state
        colliding = state.collision_static or state.collision_dynamic
        new_collision = colliding and not self.last_collision
        self.collision_events += int(new_collision)
        self.last_collision = colliding
        self.boundary_ticks += int(state.out_of_boundary)
        self.min_clearance = min(self.min_clearance, state.min_clearance_m)
        self.min_dynamic_dist = min(self.min_dynamic_dist, state.min_dynamic_dist_m)
        self.min_dynamic_clearance = min(self.min_dynamic_clearance, state.dynamic_clearance_m)
        self.dynamic_interaction_confirmed |= state.triggered_obstacle_nearby
        self.acceleration = self.motion.update_speed(speed, dt)
        self.motion.update_pose(self.start_pose, pose)
        self.motion.update_hold(self.elapsed,
            state.triggered_obstacle_nearby and self.motion.max_speed_mps > 0.02
            and self.collision_events == 0 and self.boundary_ticks == 0, yaw_rate)
        stamp = self.get_clock().now().to_msg()
        localized = self.plant.localization_pose()
        self.body_pub.publish(self._odometry(stamp, localized, "map", world_velocity=True))
        self.localization_pub.publish(self._odometry(stamp, localized, "map", world_velocity=True))
        self.odom_pub.publish(self._odometry(stamp, pose, "odom", world_velocity=False))

        joints = JointState()
        joints.header.stamp = stamp
        for leg, angle in zip(("fl", "fr", "rl", "rr"), steering):
            joints.name.extend((f"{leg}_ankle_yaw", f"{leg}_leg_pitch1", f"{leg}_leg_pitch2"))
            joints.position.extend((float(angle), math.pi / 4.0, -5.0 * math.pi / 12.0))
            joints.velocity.extend((0.0, 0.0, 0.0))
        self.joint_pub.publish(joints)

        status = DiagnosticArray()
        status.header.stamp = stamp
        diag = DiagnosticStatus(level=DiagnosticStatus.OK, name="localization", message="tracking_ready")
        diag.values = [KeyValue(key="map_loaded", value="true"),
                       KeyValue(key="session", value="tracking"),
                       KeyValue(key="reloc_ok", value="true"),
                       KeyValue(key="reloc_fitness", value="0.0"),
                       KeyValue(key="imu_sync_ok", value="true")]
        status.status = [diag]
        self.localization_status_pub.publish(status)

        map_odom = TransformStamped()
        map_odom.header.stamp = stamp
        map_odom.header.frame_id = "map"
        map_odom.child_frame_id = "odom"
        map_odom.transform.rotation.w = 1.0
        odom_body = TransformStamped()
        odom_body.header.stamp = stamp
        odom_body.header.frame_id = "odom"
        odom_body.child_frame_id = "base_link"
        odom_body.transform.translation.x = float(pose[0])
        odom_body.transform.translation.y = float(pose[1])
        odom_body.transform.translation.z = float(self.world.ground_z(*pose[:2]) + 0.775)
        q = _quaternion(pose[2])
        odom_body.transform.rotation.z, odom_body.transform.rotation.w = q[2:]
        self.tf.sendTransform([map_odom, odom_body])

        now_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        bridge = {
            "schema": "n01.live_scan_bridge.v2", "status": "LIVE_SCAN_INPUTS_READY",
            "localization_status_fresh": True, "robot_pose_receive_fresh": True,
            "pose_scan_anchor_available": True, "odom_receive_fresh": True,
            "motion_compensation_ready": True, "sensor_extrinsic_ready": True,
            "cloud_output_fresh": True, "robot_pose_publisher_count": 1,
            "pose_prediction": {"fault": "", "source_stamp_ns": now_ns,
                "source_age_s": 0.0, "source_pose": {"x": float(localized[0]),
                "y": float(localized[1]), "quaternion": list(q)}},
        }
        self.bridge_pub.publish(String(data=json.dumps(bridge, sort_keys=True)))
        self.dec_pub.publish(UInt8(data=0))
        self.estop_pub.publish(Bool(data=False))
        # Refresh the retained description for late discovery implementations.
        if int(now_mono - self.started) % 2 == 0:
            self.description_pub.publish(String(data=self.description))
        if activated:
            self.publish_cloud_and_world()
        elif new_collision:
            self.publish_world()

    def publish_cloud_and_world(self):
        elapsed = self.elapsed
        pose = self.plant.pose
        points = self.world.raycast(*pose, elapsed_s=elapsed, rays=self.rays,
                                    max_range=self.max_range)
        stamp = self.get_clock().now().to_msg()

        # GridMap uses ExactTime for /cloud + /sensor_pose, so these messages
        # must share this exact stamp and be emitted together. The scan body
        # pose is the corresponding base_link pose used by scan_planner.
        scan_body_pose = self._odometry(stamp, pose, "map")
        self.scan_body_pose_pub.publish(scan_body_pose)
        sensor_pose = self._odometry(stamp, pose, "map")
        sensor_pose.child_frame_id = "lidar_link"
        sensor_pose.pose.pose.position.z += 0.146
        self.sensor_pose_pub.publish(sensor_pose)

        a, b, c = (float(value) for value in self.world.ground_plane)
        ground_status = {
            "state": "ground_projection_ready",
            "plane": {"a": a, "b": b, "c": c, "residual": 0.005},
        }
        self.ground_status_pub.publish(
            String(data=json.dumps(ground_status, sort_keys=True)))

        # The trajectory monitor independently certifies in-place pivots from
        # the raw full-azimuth scan. Supply the same returns in lidar_link;
        # /cloud remains the map-frame input consumed by GridMap.
        c_yaw, s_yaw = math.cos(float(pose[2])), math.sin(float(pose[2]))
        delta = points[:, :2] - np.asarray(pose[:2])
        raw_points = np.empty_like(points)
        raw_points[:, 0] = c_yaw * delta[:, 0] + s_yaw * delta[:, 1]
        raw_points[:, 1] = -s_yaw * delta[:, 0] + c_yaw * delta[:, 1]
        raw_points[:, 2] = points[:, 2] - (
            float(self.world.ground_z(*pose[:2])) + 0.775 + 0.146)
        self.raw_lidar_pub.publish(_cloud(raw_points, stamp, "lidar_link"))
        self.cloud_pub.publish(_cloud(points, stamp))
        self.publish_world()

    def publish_world(self):
        if self.robot_state is None:
            return
        elapsed = self.elapsed
        motion = self.motion
        state = {"schema": "n01.sim_world_state.v2", "elapsed_s": elapsed, "mission_id": self.mission_id,
            "pose": self.plant.pose.tolist(), "speed_mps": motion.last_speed_mps,
            "yaw_rate_radps": float(self.plant.last_twist[1]),
            "accel_mps2": self.acceleration,
            "min_clearance_m": self.min_clearance if math.isfinite(self.min_clearance) else None,
            "clearance_m": (self.robot_state.min_clearance_m
                            if math.isfinite(self.robot_state.min_clearance_m) else None),
            "max_speed_mps": motion.max_speed_mps, "max_accel_mps2": motion.max_accel_mps2,
            "max_cruise_accel_mps2": motion.max_cruise_accel_mps2,
            "max_brake_decel_mps2": motion.max_brake_decel_mps2,
            "max_displacement_m": motion.max_displacement_m,
            "max_heading_change_deg": motion.max_heading_change_deg,
            "safe_hold_s": motion.safe_hold_s,
            "collision_static": self.robot_state.collision_static,
            "collision_dynamic": self.robot_state.collision_dynamic,
            "collision_count": self.collision_events,
            "out_of_boundary": self.robot_state.out_of_boundary,
            "out_of_boundary_count": self.boundary_ticks,
            "min_dynamic_dist_m": self.min_dynamic_dist if math.isfinite(self.min_dynamic_dist) else None,
            "min_dynamic_clearance_m": (self.min_dynamic_clearance
                                        if math.isfinite(self.min_dynamic_clearance) else None),
            "dynamic_interaction_confirmed": self.dynamic_interaction_confirmed,
            "obstacle_triggers_s": {item.name: item.triggered_at_s for item in self.world.obstacles
                                    if item.triggered_at_s is not None},
            "dynamic_obstacles": [{"name": item.name, "kind": item.kind,
                                   "pose": item.pose_at(elapsed),
                                   "length_m": item.dimensions[0], "width_m": item.dimensions[1]}
                                  for item in self.world.obstacles if item.active(elapsed)]}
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
