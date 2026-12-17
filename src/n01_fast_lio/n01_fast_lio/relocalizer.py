"""Saved-map relocalization for FAST-LIO2 using Open3D ICP.

The operator supplies a global initial pose (/initialpose, map frame).  The
node aligns the live FAST-LIO body cloud to the saved PCD map and publishes
the map -> n01_fast_lio_map alignment consumed by n01_fast_lio_pose_adapter.
It never publishes TF or /robot_pose itself.
"""
from __future__ import annotations

import json
import math
import os
from collections import deque
from pathlib import Path
import time

import numpy as np
import open3d as o3d
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener

from n01_fast_lio.global_relocalizer import GlobalRelocalizerEngine, _pose_yaw, _yaw_mat4
from n01_fast_lio.wheel_aid import (
    WheelZuptGuard,
    compute_degenerate_wheel_correction,
)


_POINT_FIELD_DTYPES = {
    1: "i1", 2: "u1", 3: "i2", 4: "u2",
    5: "i4", 6: "u4", 7: "f4", 8: "f8",
}


def _pointcloud_xyz_numpy(msg: PointCloud2) -> np.ndarray:
    """Decode an organized or padded PointCloud2 without a per-point Python loop."""
    fields = {field.name: field for field in msg.fields}
    xyz_fields = []
    endian = ">" if msg.is_bigendian else "<"
    for name in ("x", "y", "z"):
        field = fields.get(name)
        code = _POINT_FIELD_DTYPES.get(getattr(field, "datatype", None))
        if field is None or code not in ("f4", "f8") or int(getattr(field, "count", 1)) < 1:
            raise ValueError(f"unsupported PointCloud2 {name} field")
        size = np.dtype(code).itemsize
        offset = int(field.offset)
        if offset < 0 or offset + size > int(msg.point_step):
            raise ValueError(f"PointCloud2 {name} offset exceeds point_step")
        xyz_fields.append((name, endian + code, offset))

    width, height = int(msg.width), int(msg.height)
    point_step = int(msg.point_step)
    row_step = int(msg.row_step) or width * point_step
    if width <= 0 or height <= 0 or point_step <= 0 or row_step < width * point_step:
        return np.zeros((0, 3), dtype=np.float64)
    try:
        buffer = memoryview(msg.data)
    except TypeError:
        buffer = memoryview(bytes(msg.data))
    required = (height - 1) * row_step + width * point_step
    if buffer.nbytes < required:
        raise ValueError("PointCloud2 data is shorter than its dimensions")
    field_dtypes = [np.dtype(item[1]) for item in xyz_fields]
    field_offsets = [item[2] for item in xyz_fields]
    scalar_size = field_dtypes[0].itemsize
    if (row_step == width * point_step
            and field_dtypes[0] == field_dtypes[1] == field_dtypes[2]
            and field_offsets == [field_offsets[0] + i * scalar_size for i in range(3)]):
        pts = np.ndarray(
            shape=(height * width, 3), dtype=field_dtypes[0], buffer=buffer,
            offset=field_offsets[0], strides=(point_step, scalar_size),
        )
        if bool(getattr(msg, "is_dense", False)):
            return pts
        finite = np.isfinite(pts).all(axis=1)
        return pts if bool(finite.all()) else pts[finite]
    dtype = np.dtype({
        "names": [item[0] for item in xyz_fields],
        "formats": [item[1] for item in xyz_fields],
        "offsets": [item[2] for item in xyz_fields],
        "itemsize": point_step,
    })
    records = np.ndarray(
        shape=(height, width), dtype=dtype, buffer=buffer,
        strides=(row_step, point_step),
    ).reshape(-1)
    pts = np.column_stack((records["x"], records["y"], records["z"]))
    return pts[np.isfinite(pts).all(axis=1)]


def _icp_jump_metrics(transformation: np.ndarray) -> tuple[float, float]:
    """Return correction translation in metres and rotation in degrees."""
    delta = np.asarray(transformation, dtype=float)
    translation_m = float(np.linalg.norm(delta[:3, 3]))
    cosine = float(np.clip((np.trace(delta[:3, :3]) - 1.0) * 0.5, -1.0, 1.0))
    rotation_deg = math.degrees(math.acos(cosine))
    return translation_m, rotation_deg


def _icp_tracking_jump_rejected(
    transformation: np.ndarray, max_jump_m: float, max_jump_deg: float,
) -> bool:
    jump_m, jump_deg = _icp_jump_metrics(transformation)
    return jump_m > max_jump_m or jump_deg > max_jump_deg


def _stamp_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _rotation_vector(rotation: np.ndarray) -> np.ndarray:
    """Return the shortest SO(3) rotation vector for a rotation matrix."""
    r = np.asarray(rotation, dtype=float)[:3, :3]
    angle = math.acos(float(np.clip((np.trace(r) - 1.0) * 0.5, -1.0, 1.0)))
    if angle < 1e-9:
        return 0.5 * np.array((r[2, 1] - r[1, 2], r[0, 2] - r[2, 0],
                               r[1, 0] - r[0, 1]), dtype=float)
    if math.pi - angle < 1e-5:
        vals, vecs = np.linalg.eig(r)
        axis = np.real(vecs[:, int(np.argmin(np.abs(vals - 1.0)))])
        axis /= max(np.linalg.norm(axis), 1e-12)
        return axis * angle
    axis = np.array((r[2, 1] - r[1, 2], r[0, 2] - r[2, 0],
                     r[1, 0] - r[0, 1]), dtype=float) / (2.0 * math.sin(angle))
    return axis * angle


def _rodrigues(vector: np.ndarray) -> np.ndarray:
    vector = np.asarray(vector, dtype=float).reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    axis = vector / angle
    skew = np.array(((0.0, -axis[2], axis[1]), (axis[2], 0.0, -axis[0]),
                     (-axis[1], axis[0], 0.0)), dtype=float)
    return np.eye(3) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def _interpolate_odom_sample(samples, stamp_sec: float, max_dt: float = 0.15):
    """Closest/bracketed odometry at a cloud timestamp, or None when stale."""
    if not samples:
        return None
    ordered = sorted(samples, key=lambda item: item[0])
    closest = min(ordered, key=lambda item: abs(item[0] - stamp_sec))
    if abs(closest[0] - stamp_sec) > max_dt:
        return None
    before = next((item for item in reversed(ordered) if item[0] <= stamp_sec), None)
    after = next((item for item in ordered if item[0] >= stamp_sec), None)
    if before is None or after is None or after[0] <= before[0] + 1e-9:
        return closest[1].copy(), float(closest[2]), abs(closest[0] - stamp_sec)
    ratio = float(np.clip((stamp_sec - before[0]) / (after[0] - before[0]), 0.0, 1.0))
    pose = np.eye(4)
    pose[:3, 3] = (1.0 - ratio) * before[1][:3, 3] + ratio * after[1][:3, 3]
    relative = before[1][:3, :3].T @ after[1][:3, :3]
    pose[:3, :3] = before[1][:3, :3] @ _rodrigues(ratio * _rotation_vector(relative))
    yaw_rate = (1.0 - ratio) * float(before[2]) + ratio * float(after[2])
    return pose, yaw_rate, min(abs(before[0] - stamp_sec), abs(after[0] - stamp_sec))


def _project_degenerate_translation(correction: np.ndarray, target_normals: np.ndarray,
                                    ratio_threshold: float = 0.04,
                                    return_axis: bool = False):
    """Remove ICP translation along an unobservable XY corridor direction."""
    result = np.asarray(correction, dtype=float).copy()
    normals = np.asarray(target_normals, dtype=float).reshape(-1, 3)
    xy = normals[:, :2]
    xy = xy[np.linalg.norm(xy, axis=1) > 1e-6]
    if len(xy) < 3:
        return (result, False, None) if return_axis else (result, False)
    hessian = xy.T @ xy
    values, vectors = np.linalg.eigh(hessian)
    if values[-1] <= 1e-12 or values[0] / values[-1] >= ratio_threshold:
        return (result, False, None) if return_axis else (result, False)
    unobservable = vectors[:, 0]
    delta_xy = result[:2, 3]
    result[:2, 3] = delta_xy - unobservable * float(unobservable @ delta_xy)
    return (result, True, unobservable) if return_axis else (result, True)


def _integrate_wheel_body_x(samples, start_sec: float, end_sec: float):
    """Trapezoid-integrate vx over a fully bracketed time interval."""
    if end_sec <= start_sec or len(samples) < 2:
        return None
    ordered = sorted(samples, key=lambda item: item[0])
    if ordered[0][0] > start_sec or ordered[-1][0] < end_sec:
        return None

    def interpolate(stamp):
        before = max((item for item in ordered if item[0] <= stamp), key=lambda x: x[0])
        after = min((item for item in ordered if item[0] >= stamp), key=lambda x: x[0])
        if after[0] <= before[0] + 1e-12:
            return (stamp, before[1], before[2], before[3])
        ratio = (stamp - before[0]) / (after[0] - before[0])
        return (stamp,) + tuple(
            (1.0 - ratio) * before[i] + ratio * after[i] for i in range(1, 4))

    segment = [interpolate(start_sec)]
    segment.extend(item for item in ordered if start_sec < item[0] < end_sec)
    segment.append(interpolate(end_sec))
    distance = sum(
        0.5 * (a[1] + b[1]) * (b[0] - a[0])
        for a, b in zip(segment, segment[1:]))
    max_wz = max(abs(item[3]) for item in segment)
    return float(distance), float(max_wz)


def _blend_icp_correction(correction: np.ndarray, alpha: float) -> np.ndarray:
    """Blend identity toward an ICP correction in translation and SO(3)."""
    alpha = float(np.clip(alpha, 0.0, 1.0))
    blended = np.eye(4)
    blended[:3, 3] = alpha * np.asarray(correction, dtype=float)[:3, 3]
    blended[:3, :3] = _rodrigues(alpha * _rotation_vector(correction[:3, :3]))
    return blended


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _qnorm(q):
    n = math.sqrt(sum(v * v for v in q))
    if n <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(v / n for v in q)


def _qmat(q):
    x, y, z, w = _qnorm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def _mat4(p, q):
    t = np.eye(4)
    t[:3, :3] = _qmat(q)
    t[:3, 3] = p
    return t


def _pose_mat(msg):
    pose = getattr(msg, "pose", msg)
    if hasattr(pose, "pose"):
        pose = pose.pose
    p = pose.position
    q = pose.orientation
    return _mat4((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


def _transform_msg(t):
    tr = t.transform.translation
    q = t.transform.rotation
    return _mat4((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))


def _mat_pose(m):
    from geometry_msgs.msg import Pose
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in m[:3, 3])
    # quaternion from rotation matrix
    r = m[:3, :3]
    tr = np.trace(r)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = _qnorm((x, y, z, w))
    return pose


class FastLioRelocalizer(Node):
    def __init__(self) -> None:
        super().__init__("n01_fast_lio_relocalizer")
        self.declare_parameter("map_file_path", "/home/demo/lyy/slam_data/maps/mapping_lite_20261109_140536_087.pcd")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("fastlio_map_frame", "n01_fast_lio_map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("imu_frame", "imu_link")
        self.declare_parameter("cloud_topic", "/n01/fast_lio/cloud_registered_body")
        self.declare_parameter("odom_topic", "/n01/fast_lio/odometry")
        self.declare_parameter("initialpose_topic", "/initialpose")
        self.declare_parameter("alignment_topic", "/n01/fast_lio/map_alignment")
        self.declare_parameter("status_topic", "/n01/fast_lio/relocalization_status")
        self.declare_parameter("reference_map_topic", "/n01/fast_lio/reference_map")
        self.declare_parameter("voxel_m", 0.2)
        self.declare_parameter("max_correspondence_m", 0.6)
        self.declare_parameter("max_iterations", 30)
        self.declare_parameter("min_fitness", 0.30)
        self.declare_parameter("icp_period_s", 1.0)
        self.declare_parameter("max_points", 120000)
        self.declare_parameter("auto_relocalize", True)
        self.declare_parameter("last_known_pose_path", "/home/demo/lyy/n01_runtime/last_known_pose.json")
        self.declare_parameter("auto_min_fitness", 0.55)
        self.declare_parameter("auto_max_rmse", 0.085)
        self.declare_parameter("ambiguity_margin", 0.06)
        self.declare_parameter("global_search_period_s", 3.0)
        self.declare_parameter("max_track_jump_m", 0.6)
        self.declare_parameter("max_track_jump_deg", 15.0)
        self.declare_parameter("max_icp_yaw_rate_radps", 0.15)
        self.declare_parameter("icp_smooth_alpha", 0.25)
        self.declare_parameter("wheel_odom_topic", "/odom")
        self.declare_parameter("wheel_aid_enabled", True)
        self.declare_parameter("wheel_time_offset_s", -0.03)
        self.map_file_path = str(self.get_parameter("map_file_path").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.fastlio_map_frame = str(self.get_parameter("fastlio_map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.imu_frame = str(self.get_parameter("imu_frame").value)
        self.voxel = float(self.get_parameter("voxel_m").value)
        self.max_corr = float(self.get_parameter("max_correspondence_m").value)
        self.max_iter = int(self.get_parameter("max_iterations").value)
        self.min_fitness = float(self.get_parameter("min_fitness").value)
        self.icp_period = float(self.get_parameter("icp_period_s").value)
        self.max_points = int(self.get_parameter("max_points").value)
        self.auto_relocalize = bool(self.get_parameter("auto_relocalize").value)
        self.last_known_pose_path = str(self.get_parameter("last_known_pose_path").value)
        self.auto_min_fitness = float(self.get_parameter("auto_min_fitness").value)
        self.auto_max_rmse = float(self.get_parameter("auto_max_rmse").value)
        self.ambiguity_margin = float(self.get_parameter("ambiguity_margin").value)
        self.global_search_period = float(self.get_parameter("global_search_period_s").value)
        self.max_track_jump_m = float(self.get_parameter("max_track_jump_m").value)
        self.max_track_jump_deg = float(self.get_parameter("max_track_jump_deg").value)
        self.max_icp_yaw_rate = float(self.get_parameter("max_icp_yaw_rate_radps").value)
        self.icp_smooth_alpha = float(self.get_parameter("icp_smooth_alpha").value)
        self.wheel_aid_enabled = bool(self.get_parameter("wheel_aid_enabled").value)
        self.wheel_time_offset = float(self.get_parameter("wheel_time_offset_s").value)
        self.map_cloud = o3d.geometry.PointCloud()
        self.engine: GlobalRelocalizerEngine | None = None
        self.map_loaded = self._load_map(self.map_file_path)
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.odom = None
        self.odom_rx = 0.0
        self.odom_buffer = deque(maxlen=40)
        self.wheel_buffer = deque(maxlen=400)
        self.wheel_zupt_guard = WheelZuptGuard()
        self.prev_icp_stamp = None
        self.prev_icp_map_xy = None
        self.cloud = None
        self.cloud_rx = 0.0
        self.has_initial = False
        self.T_map_fastlio = None
        self.last_icp = 0.0
        self.last_auto_try = 0.0
        self.last_pose_save = 0.0
        self._priors_tried = False
        self._submap_frames: list[tuple[np.ndarray, np.ndarray]] = []
        self.valid = False
        self.fitness = 0.0
        self.rmse = float("inf")
        self.struct_fitness = 0.0
        self.alignment_pub = self.create_publisher(PoseStamped, str(self.get_parameter("alignment_topic").value), 10)
        self.status_pub = self.create_publisher(String, str(self.get_parameter("status_topic").value), 10)
        map_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reference_map_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter("reference_map_topic").value), map_qos)
        if self.map_loaded:
            header = Header()
            header.frame_id = self.map_frame
            reference = point_cloud2.create_cloud_xyz32(
                header, np.asarray(self.map_cloud.points, dtype=np.float32).tolist())
            self.reference_map_pub.publish(reference)
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10)
        self.create_subscription(
            Odometry, str(self.get_parameter("wheel_odom_topic").value),
            self._on_wheel_odom, 50)
        self.create_subscription(PointCloud2, str(self.get_parameter("cloud_topic").value), self._on_cloud, 10)
        self.create_subscription(PoseWithCovarianceStamped,
                                 str(self.get_parameter("initialpose_topic").value), self._on_initialpose, 10)
        self.create_timer(0.2, self._tick)
        self.get_logger().warn(
            "FAST-LIO relocalizer: saved PCD + /initialpose + Open3D ICP; "
            f"map_loaded={self.map_loaded}")

    def _load_map(self, path):
        try:
            pcd = o3d.io.read_point_cloud(path)
            if not pcd.has_points():
                self.get_logger().error(f"map PCD has no points: {path}")
                return False
            pcd = pcd.voxel_down_sample(self.voxel)
            pts = np.asarray(pcd.points)
            self.map_cloud.points = o3d.utility.Vector3dVector(pts)
            self.map_cloud.estimate_normals(
                search_param=o3d.geometry.KDTreeSearchParamHybrid(
                    radius=max(0.5, self.voxel * 3.0), max_nn=30))
            ground_plane = None
            sidecar = Path(str(path) + ".n01.json")
            if sidecar.is_file():
                try:
                    metadata = json.loads(sidecar.read_text(encoding="utf-8"))
                    ground_plane = (metadata.get("ground_plane", metadata.get("ground"))
                                    if isinstance(metadata, dict) else None)
                except (OSError, ValueError):
                    self.get_logger().warn(f"ignoring invalid map sidecar: {sidecar}")
            self.engine = GlobalRelocalizerEngine(
                self.map_cloud,
                voxel_m=self.voxel,
                max_correspondence_m=self.max_corr,
                max_iterations=self.max_iter,
                auto_min_fitness=self.auto_min_fitness,
                auto_max_rmse=self.auto_max_rmse,
                ambiguity_margin=self.ambiguity_margin,
                ground_plane=ground_plane,
            )
            self.get_logger().info(f"loaded saved map {path}: {len(pts)} points after voxel {self.voxel}")
            return True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"cannot load map {path}: {type(exc).__name__}: {exc}")
            return False

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        self.odom_rx = time.monotonic()
        stamp = _stamp_sec(msg.header.stamp)
        yaw_rate = float(msg.twist.twist.angular.z)
        self.odom_buffer.append((stamp, _pose_mat(msg.pose), yaw_rate))
        while self.odom_buffer and stamp - self.odom_buffer[0][0] > 3.0:
            self.odom_buffer.popleft()

    def _on_wheel_odom(self, msg: Odometry) -> None:
        stamp = _stamp_sec(msg.header.stamp)
        twist = msg.twist.twist
        sample = (stamp, float(twist.linear.x), float(twist.linear.y),
                  float(twist.angular.z))
        self.wheel_buffer.append(sample)
        self.wheel_zupt_guard.update(sample[1], sample[2], sample[3], stamp)
        while self.wheel_buffer and stamp - self.wheel_buffer[0][0] > 5.0:
            self.wheel_buffer.popleft()

    def _on_cloud(self, msg: PointCloud2) -> None:
        self.cloud = msg
        self.cloud_rx = time.monotonic()

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        if msg.header.frame_id.lstrip("/") != self.map_frame:
            self.get_logger().warn(f"initialpose frame {msg.header.frame_id!r} != {self.map_frame!r}")
            return
        if self.odom is None:
            self.get_logger().warn("initialpose received before FAST-LIO odometry")
            return
        try:
            t_imu_base = self.tf_buffer.lookup_transform(
                self.imu_frame, self.base_frame, rclpy.time.Time())
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"initialpose: missing TF imu<-base: {exc}", throttle_duration_sec=2.0)
            return
        T_map_base_init = _pose_mat(msg.pose)
        T_fastlio_imu = _pose_mat(self.odom.pose)
        T_imu_base = _transform_msg(t_imu_base)
        T_fastlio_base = T_fastlio_imu @ T_imu_base
        self.T_map_fastlio = T_map_base_init @ np.linalg.inv(T_fastlio_base)
        self.has_initial = True
        self.valid = False
        self.prev_icp_stamp = None
        self.prev_icp_map_xy = None
        self._status("ICP_PENDING", "initialpose accepted; waiting for ICP")
        self._try_icp(force=True)

    def _publish_alignment(self) -> None:
        if self.T_map_fastlio is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose = _mat_pose(self.T_map_fastlio)
        self.alignment_pub.publish(msg)

    def _status(self, state, reason="") -> None:
        payload = {
            "state": state,
            "reason": reason,
            "map_file_path": self.map_file_path,
            "map_loaded": self.map_loaded,
            "has_initialpose": self.has_initial,
            "valid": self.valid,
            "fitness": round(self.fitness, 4),
            "tight_fitness": round(self.fitness, 4),
            "inlier_rmse": (None if not math.isfinite(self.rmse) else round(self.rmse, 4)),
            "struct_fitness": round(self.struct_fitness, 4),
        }
        self.status_pub.publish(String(data=json.dumps(payload)))

    def _read_cloud_pts(self) -> np.ndarray:
        try:
            arr = _pointcloud_xyz_numpy(self.cloud)
        except (AttributeError, BufferError, TypeError, ValueError):
            # Preserve compatibility with unusual/custom PointCloud2 layouts.
            arr = np.asarray([
                (float(p[0]), float(p[1]), float(p[2]))
                for p in point_cloud2.read_points(
                    self.cloud, field_names=("x", "y", "z"), skip_nans=True)
            ], dtype=float).reshape(-1, 3)
        if len(arr) > self.max_points:
            stride = max(1, math.ceil(len(arr) / self.max_points))
            arr = arr[::stride]
        return arr

    def _load_last_known_prior(self) -> tuple[float, float, float] | None:
        p = Path(self.last_known_pose_path)
        if not p.is_file():
            return None
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001
            return None
        if not isinstance(data, dict):
            return None
        entry = data.get(self.map_file_path)
        if not isinstance(entry, dict):
            target_name = Path(self.map_file_path).name
            for k, v in data.items():
                if Path(str(k)).name == target_name and isinstance(v, dict):
                    entry = v
                    break
        if not isinstance(entry, dict):
            return None
        try:
            return float(entry["x"]), float(entry["y"]), float(entry["yaw"])
        except (KeyError, TypeError, ValueError):
            return None

    def _save_last_known_pose(self, T_map_base: np.ndarray) -> None:
        now = time.monotonic()
        if now - self.last_pose_save < 5.0:
            return
        self.last_pose_save = now
        p = Path(self.last_known_pose_path)
        try:
            data = json.loads(p.read_text(encoding="utf-8")) if p.is_file() else {}
            if not isinstance(data, dict):
                data = {}
            data[self.map_file_path] = {
                "x": round(float(T_map_base[0, 3]), 4),
                "y": round(float(T_map_base[1, 3]), 4),
                "yaw": round(_pose_yaw(T_map_base), 4),
                "updated_at": round(time.time(), 2),
            }
            p.parent.mkdir(parents=True, exist_ok=True)
            tmp = p.with_suffix(p.suffix + f".{os.getpid()}.tmp")
            tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
            os.replace(tmp, p)
        except Exception:  # noqa: BLE001
            pass

    def _update_submap_and_query(self, pts_imu: np.ndarray, T_fastlio_imu: np.ndarray) -> np.ndarray:
        """Accumulate up to 5 motion-spaced keyframes in gravity-aligned local frame."""
        pos = T_fastlio_imu[:3, 3].copy()
        pts_fl = pts_imu @ T_fastlio_imu[:3, :3].T + pos
        if not self._submap_frames or np.linalg.norm(pos[:2] - self._submap_frames[-1][0][:2]) >= 0.4:
            self._submap_frames.append((pos, pts_fl))
            if len(self._submap_frames) > 5:
                self._submap_frames.pop(0)
        if len(self._submap_frames) > 1:
            merged_fl = np.vstack([f[1] for f in self._submap_frames])
        else:
            merged_fl = pts_fl
        # Shift to current IMU origin (still gravity-aligned by FAST-LIO2).
        return merged_fl - pos

    def _try_auto_relocalize(self) -> None:
        now = time.monotonic()
        if not self.auto_relocalize or self.engine is None or not self.map_loaded:
            self._status("WAITING_MAP_OR_INITIALPOSE")
            return
        if self.cloud is None or now - self.cloud_rx > 3.0:
            self._status("WAITING_CLOUD")
            return
        if self.odom is None or now - self.odom_rx > 3.0:
            self._status("WAITING_ODOM")
            return
        if now - self.last_auto_try < self.global_search_period and self._priors_tried:
            return
        self.last_auto_try = now
        try:
            t_imu_base = self.tf_buffer.lookup_transform(
                self.imu_frame, self.base_frame, rclpy.time.Time())
        except Exception as exc:  # noqa: BLE001
            self._status("WAITING_TF", str(exc))
            return

        pts_imu = self._read_cloud_pts()
        if len(pts_imu) < 50:
            self._status("WAITING_CLOUD_POINTS", f"points={len(pts_imu)}")
            return

        T_fastlio_imu = _pose_mat(self.odom.pose)
        T_imu_base = _transform_msg(t_imu_base)
        T_grav_only = np.eye(4, dtype=float)
        T_grav_only[:3, :3] = T_fastlio_imu[:3, :3]
        T_grav_inv = np.linalg.inv(T_grav_only)
        query_grav = self._update_submap_and_query(pts_imu, T_fastlio_imu)

        # Tier 1: fast startup check on last_known_pose + map origin.
        if not self._priors_tried:
            self._priors_tried = True
            priors: list[tuple[str, np.ndarray]] = []
            last_pose = self._load_last_known_prior()
            if last_pose is not None:
                lx, ly, lyaw = last_pose
                T_map_imu_p = _yaw_mat4(lx, ly, 0.0, lyaw) @ np.linalg.inv(T_imu_base)
                priors.append(("last_known_pose", T_map_imu_p @ T_grav_inv))
            T_map_imu_o = np.linalg.inv(T_imu_base)
            priors.append(("map_origin", T_map_imu_o @ T_grav_inv))
            res = self.engine.try_priors(query_grav, priors)
            if res.status == "AUTO_PRIOR_OK" and res.transform is not None:
                T_map_imu = res.transform @ T_grav_only
                self.T_map_fastlio = T_map_imu @ np.linalg.inv(T_fastlio_imu)
                self.has_initial = True
                self.valid = True
                self.prev_icp_stamp = None
                self.prev_icp_map_xy = None
                self.fitness = res.fitness
                self.rmse = res.rmse
                self.struct_fitness = res.struct_fitness
                self._submap_frames.clear()
                self._publish_alignment()
                self._status("AUTO_PRIOR_OK", res.reason)
                self.get_logger().info(f"FAST-LIO auto-relocalized (Tier 1): {res.reason}")
                return

        # Tier 2: 4-DoF gravity-aligned global search + corridor ambiguity guard.
        res = self.engine.search_global(query_grav)
        self.fitness = res.fitness
        self.rmse = res.rmse
        self.struct_fitness = res.struct_fitness
        if res.status == "AUTO_GLOBAL_OK" and res.transform is not None:
            T_map_imu = res.transform @ T_grav_only
            self.T_map_fastlio = T_map_imu @ np.linalg.inv(T_fastlio_imu)
            self.has_initial = True
            self.valid = True
            self.prev_icp_stamp = None
            self.prev_icp_map_xy = None
            self._submap_frames.clear()
            self._publish_alignment()
            self._status("AUTO_GLOBAL_OK", res.reason)
            self.get_logger().info(f"FAST-LIO auto-relocalized (Tier 2): {res.reason}")
            return
        self.valid = False
        self._status(res.status, f"{res.reason}; move 1-2m or send /initialpose")

    def _try_icp(self, force=False) -> None:
        now = time.monotonic()
        if not force and now - self.last_icp < self.icp_period:
            return
        self.last_icp = now
        if not self.map_loaded:
            self._status("WAITING_MAP_OR_INITIALPOSE")
            return
        if not self.has_initial:
            self._try_auto_relocalize()
            return
        if self.cloud is None or now - self.cloud_rx > 3.0:
            self._status("WAITING_CLOUD")
            return
        if self.odom is None or now - self.odom_rx > 3.0:
            self._status("WAITING_ODOM")
            return
        cloud_stamp = _stamp_sec(self.cloud.header.stamp)
        if (self.wheel_aid_enabled and self.valid
                and self.wheel_zupt_guard.is_stationary(cloud_stamp)):
            self._publish_alignment()
            self._status("ICP_SKIP_ZUPT", "wheel twist stationary; keeping valid alignment")
            return
        try:
            t_imu_base = self.tf_buffer.lookup_transform(
                self.imu_frame, self.base_frame, rclpy.time.Time())
        except Exception as exc:  # noqa: BLE001
            self._status("WAITING_TF", str(exc))
            return
        odom_sample = _interpolate_odom_sample(self.odom_buffer, cloud_stamp)
        if odom_sample is None:
            self._status("ICP_SKIP_ODOM_TIME", f"no odom within 0.15s of cloud t={cloud_stamp:.3f}")
            return
        T_fastlio_imu, yaw_rate, odom_dt = odom_sample
        if self.valid and abs(yaw_rate) > self.max_icp_yaw_rate:
            self._publish_alignment()
            self._status(
                "ICP_SKIP_ROTATING",
                f"yaw_rate={yaw_rate:.3f}rad/s > {self.max_icp_yaw_rate:.3f}rad/s; dt={odom_dt:.3f}s",
            )
            return
        T_imu_base = _transform_msg(t_imu_base)
        T_map_imu = self.T_map_fastlio @ T_fastlio_imu
        pts = self._read_cloud_pts()
        if len(pts) < 50:
            self._status("WAITING_CLOUD_POINTS", f"points={len(pts)}")
            return
        r = T_map_imu[:3, :3]
        t = T_map_imu[:3, 3]
        pts_map = pts @ r.T + t
        source = o3d.geometry.PointCloud()
        source.points = o3d.utility.Vector3dVector(pts_map)
        source = source.voxel_down_sample(self.voxel)
        init_t = np.eye(4)
        if not self.valid:
            coarse_corr = max(1.5, self.max_corr * 2.5)
            coarse = o3d.pipelines.registration.registration_icp(
                source, self.map_cloud, coarse_corr, init_t,
                o3d.pipelines.registration.TransformationEstimationPointToPoint(),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=min(20, self.max_iter)))
            init_t = coarse.transformation
        estimation = (
            o3d.pipelines.registration.TransformationEstimationPointToPlane()
            if self.map_cloud.has_normals()
            else o3d.pipelines.registration.TransformationEstimationPointToPoint()
        )
        was_tracking = self.valid
        reg = o3d.pipelines.registration.registration_icp(
            source, self.map_cloud, self.max_corr, init_t,
            estimation,
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=self.max_iter))
        self.fitness = float(reg.fitness)
        self.rmse = float(reg.inlier_rmse)
        jump_m, jump_deg = _icp_jump_metrics(reg.transformation)
        if was_tracking and _icp_tracking_jump_rejected(
                reg.transformation, self.max_track_jump_m, self.max_track_jump_deg):
            self.valid = True
            self._publish_alignment()
            self._status(
                "ICP_JUMP_REJECTED",
                f"correction jump={jump_m:.3f}m/{jump_deg:.1f}deg exceeds "
                f"{self.max_track_jump_m:.3f}m/{self.max_track_jump_deg:.1f}deg",
            )
            return
        correction = np.asarray(reg.transformation, dtype=float)
        degenerate = False
        deg_axis = None
        if was_tracking and self.map_cloud.has_normals():
            correspondence = np.asarray(reg.correspondence_set)
            if correspondence.ndim == 2 and correspondence.shape[1] >= 2 and len(correspondence):
                target_indices = correspondence[:, 1].astype(int)
                normals = np.asarray(self.map_cloud.normals)[target_indices]
                correction, degenerate, deg_axis = _project_degenerate_translation(
                    correction, normals, return_axis=True)
        # ICP is only allowed to correct map XY and yaw.  FAST-LIO owns gravity;
        # accepting ICP roll/pitch/Z here is the historical flying-robot failure.
        correction = _yaw_mat4(
            correction[0, 3], correction[1, 3], 0.0, _pose_yaw(correction))
        alpha = self.icp_smooth_alpha if was_tracking else 1.0
        applied_correction = _blend_icp_correction(correction, alpha)
        wheel_status = "INACTIVE"
        if (was_tracking and self.wheel_aid_enabled and degenerate
                and deg_axis is not None and self.prev_icp_stamp is not None
                and self.prev_icp_map_xy is not None):
            wheel_motion = _integrate_wheel_body_x(
                self.wheel_buffer,
                self.prev_icp_stamp + self.wheel_time_offset,
                cloud_stamp + self.wheel_time_offset,
            )
            if wheel_motion is not None:
                d_wheel_x, max_wz = wheel_motion
                d_lio_xy = T_map_imu[:2, 3] - self.prev_icp_map_xy
                delta_xy, wheel_status = compute_degenerate_wheel_correction(
                    d_wheel_x, d_lio_xy, _pose_yaw(T_map_imu), deg_axis,
                    max_wz, alpha=self.icp_smooth_alpha)
                applied_correction[0, 3] += delta_xy[0]
                applied_correction[1, 3] += delta_xy[1]
        T_map_imu_corrected = applied_correction @ T_map_imu
        # Put the IMU origin back on the local floor before verification.  The
        # scan floor is measured after applying the actual IMU gravity rotation.
        rotated_pts = pts @ T_map_imu_corrected[:3, :3].T
        scan_floor_z = float(np.percentile(rotated_pts[:, 2], 5))
        expected_z = (self.engine.local_floor_z(
            T_map_imu_corrected[0, 3], T_map_imu_corrected[1, 3]) - scan_floor_z)
        z_limit = 0.25 if was_tracking else self.engine.max_z_err_m
        T_map_imu_corrected[2, 3] = float(np.clip(
            T_map_imu_corrected[2, 3], expected_z - z_limit, expected_z + z_limit))
        pts_map_corrected = (pts @ T_map_imu_corrected[:3, :3].T
                             + T_map_imu_corrected[:3, 3])
        check = self.engine.verify_map_points(
            pts_map_corrected, T_map_imu_corrected, strict=not was_tracking,
            tilt_pose=T_map_imu_corrected @ T_imu_base)
        self.fitness = check.tight_fitness
        self.rmse = check.tight_rmse
        self.struct_fitness = check.struct_fitness
        if not check.ok:
            if was_tracking:
                self.valid = True
                self._publish_alignment()
                self._status("ICP_VERIFY_REJECTED", check.reason)
            else:
                self.valid = False
                self._status("ICP_REJECTED", check.reason)
            return
        self.T_map_fastlio = T_map_imu_corrected @ np.linalg.inv(T_fastlio_imu)
        self.valid = True
        self.prev_icp_stamp = cloud_stamp
        self.prev_icp_map_xy = T_map_imu_corrected[:2, 3].copy()
        self._publish_alignment()
        self._save_last_known_pose(T_map_imu_corrected @ T_imu_base)
        self._status(
            "ICP_OK",
            f"fitness={self.fitness:.3f}; alpha={alpha:.2f}"
            + ("; corridor longitudinal correction projected" if degenerate else "")
            + (f"; {wheel_status}" if wheel_status != "INACTIVE" else ""),
        )

    def _tick(self) -> None:
        self._try_icp()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FastLioRelocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
