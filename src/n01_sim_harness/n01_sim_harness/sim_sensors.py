"""Create stamped sensor and pose messages from the simulated plant."""
import json
import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

from .lidar_model import BODY_HEIGHT_M, LidarConfig, sensor_origin
from .scene_geometry import orientation

_DEFAULT_LIDAR = LidarConfig()
LIDAR_HEIGHT_M = _DEFAULT_LIDAR.offset_z_m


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


def odometry(stamp, pose, parent, floor_z, twist, *, world_velocity=False):
    x, y, yaw = pose
    msg = Odometry()
    msg.header.stamp = stamp
    msg.header.frame_id = parent
    msg.child_frame_id = "base_link"
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.position.z = float(floor_z + BODY_HEIGHT_M)
    q = orientation(yaw)
    msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = q[:2]
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q[2:]
    v_body = float(twist[0])
    if world_velocity:
        # Match live_scan_bridge.py /body_pose contract (map-frame d(xyz)/dt).
        msg.twist.twist.linear.x = v_body * math.cos(yaw)
        msg.twist.twist.linear.y = v_body * math.sin(yaw)
    else:
        msg.twist.twist.linear.x = v_body
    msg.twist.twist.angular.z = float(twist[1])
    return msg

def body_transforms(body):
    stamp = body.header.stamp
    map_odom = TransformStamped(child_frame_id="odom")
    map_odom.header.stamp = stamp
    map_odom.header.frame_id = "map"
    map_odom.transform.rotation.w = 1.0
    odom_body = TransformStamped(child_frame_id=body.child_frame_id)
    odom_body.header = body.header
    position = body.pose.pose.position
    translation = odom_body.transform.translation
    translation.x, translation.y, translation.z = position.x, position.y, position.z
    odom_body.transform.rotation = body.pose.pose.orientation
    body_footprint = TransformStamped(child_frame_id="base_footprint")
    body_footprint.header.stamp = stamp
    body_footprint.header.frame_id = body.child_frame_id
    body_footprint.transform.translation.z = -BODY_HEIGHT_M
    body_footprint.transform.rotation.w = 1.0
    return [map_odom, odom_body, body_footprint]


def lidar_mount_transform(stamp, config):
    mount = TransformStamped(child_frame_id="lidar_link")
    mount.header.stamp = stamp
    mount.header.frame_id = "base_link"
    translation = mount.transform.translation
    translation.x, translation.y, translation.z = (
        float(config.offset_x_m), float(config.offset_y_m), float(config.offset_z_m))
    rotation = mount.transform.rotation
    rotation.x, rotation.y, rotation.z, rotation.w = orientation(0, math.radians(config.pitch_deg))
    return mount


def sensor_pose(stamp, pose, floor_z, twist, config):
    msg = odometry(stamp, pose, "map", floor_z, twist)
    msg.child_frame_id = "lidar_link"
    position, rotation = msg.pose.pose.position, msg.pose.pose.orientation
    position.x, position.y, position.z = sensor_origin(pose, floor_z, config)
    rotation.x, rotation.y, rotation.z, rotation.w = orientation(pose[2], math.radians(config.pitch_deg))
    return msg


def cloud_pair(points, stamp, pose, floor_z, config=_DEFAULT_LIDAR):
    """Supply map returns and lidar-local returns for pivot certification."""
    c_yaw, s_yaw = math.cos(pose[2]), math.sin(pose[2])
    pitch = math.radians(config.pitch_deg)
    c_pitch, s_pitch = math.cos(pitch), math.sin(pitch)
    dx, dy, dz = (points - sensor_origin(pose, floor_z, config)).T
    forward = c_yaw * dx + s_yaw * dy
    raw_points = np.empty_like(points)
    raw_points[:, 0] = c_pitch * forward - s_pitch * dz
    raw_points[:, 1] = c_yaw * dy - s_yaw * dx
    raw_points[:, 2] = s_pitch * forward + c_pitch * dz
    return _cloud(points, stamp), _cloud(raw_points, stamp, "lidar_link")


class ScanPublisher:
    def __init__(self, node, config=_DEFAULT_LIDAR):
        self.config = config
        self.sensor_pose = node.create_publisher(Odometry, "/sensor_pose", qos_profile_sensor_data)
        self.body_pose = node.create_publisher(
            Odometry, "/n01/live_navigation/scan_body_pose", qos_profile_sensor_data)
        self.cloud = node.create_publisher(PointCloud2, "/cloud", qos_profile_sensor_data)
        self.raw_lidar = node.create_publisher(PointCloud2, "/livox/lidar", qos_profile_sensor_data)
        self.ground_status = node.create_publisher(String, "/n01/ground_reference/status", 10)

    def publish(self, points, stamp, pose, floor_z, twist, ground_plane):
        # GridMap synchronizes the cloud and poses by their exact timestamps.
        self.body_pose.publish(odometry(stamp, pose, "map", floor_z, twist))
        self.sensor_pose.publish(sensor_pose(stamp, pose, floor_z, twist, self.config))
        a, b, c = map(float, ground_plane)
        ground_status = {
            "state": "ground_projection_ready",
            "plane": {"a": a, "b": b, "c": c, "residual": 0.005},
        }
        self.ground_status.publish(String(data=json.dumps(ground_status, sort_keys=True)))
        cloud, raw_lidar = cloud_pair(points, stamp, pose, floor_z, self.config)
        self.raw_lidar.publish(raw_lidar)
        self.cloud.publish(cloud)


def bridge_status(stamp, localized, body):
    rotation = body.pose.pose.orientation

    now_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    bridge = {
        "schema": "n01.live_scan_bridge.v2", "status": "LIVE_SCAN_INPUTS_READY",
        "localization_status_fresh": True, "robot_pose_receive_fresh": True,
        "pose_scan_anchor_available": True, "odom_receive_fresh": True,
        "motion_compensation_ready": True, "sensor_extrinsic_ready": True,
        "cloud_output_fresh": True, "robot_pose_publisher_count": 1,
        "pose_prediction": {"fault": "", "source_stamp_ns": now_ns,
            "source_age_s": 0.0, "source_pose": {"x": float(localized[0]),
            "y": float(localized[1]), "quaternion": [rotation.x, rotation.y, rotation.z, rotation.w]}},
    }
    return String(data=json.dumps(bridge, sort_keys=True))
