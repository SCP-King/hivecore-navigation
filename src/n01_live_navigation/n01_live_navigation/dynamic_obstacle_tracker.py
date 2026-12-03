"""Visualization-only unmatched-return tracker; native SCAN remains the planner obstacle source."""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .core import (
    decode_pointcloud_xyz, cluster_xy_points, estimate_velocity,
    ground_z_from_body_pose, sensor_cloud_stamp_gate, ground_plane_height_band,
)


class DynamicObstacleTracker(Node):
    def __init__(self):
        super().__init__("n01_live_dynamic_obstacle_tracker")
        self.declare_parameter("cloud_topic", "/cloud")
        self.declare_parameter("static_topic", "/grid_map/static_occupancy")
        self.reference_updates_enabled = bool(self.declare_parameter('reference_updates_enabled', False).value)
        self.declare_parameter("map_frame", "map")
        # Fallback local ground in the active map; /body_pose refines it.
        self.declare_parameter("ground_z_map_m", 0.139)
        self.declare_parameter("use_map_ground_plane", False)
        self.declare_parameter("ground_slope_x", 0.0)
        self.declare_parameter("ground_slope_y", 0.0)
        self.declare_parameter("body_height_m", 0.90)
        self.declare_parameter("body_to_ground_m", 0.778)
        self.declare_parameter("body_pose_topic", "/body_pose")
        self.declare_parameter("body_pose_timeout_s", 0.5)
        self.declare_parameter("voxel_size_m", 0.30)
        self.declare_parameter("cluster_cell_m", 0.35)
        self.declare_parameter("min_cluster_points", 6)
        self.declare_parameter("max_points", 100000)
        self.declare_parameter("track_timeout_s", 1.0)
        self.declare_parameter("association_distance_m", 0.8)
        self.declare_parameter("max_cloud_age_s", 0.9)
        get = lambda name: self.get_parameter(name).value
        self.map_frame = str(get("map_frame"))
        self.ground_z_fallback = float(get("ground_z_map_m"))
        self.use_map_ground_plane = bool(get("use_map_ground_plane"))
        self.ground_slope_x = float(get("ground_slope_x"))
        self.ground_slope_y = float(get("ground_slope_y"))
        self.ground_z = self.ground_z_fallback
        self.ground_z_body_pose = None
        self.body_xy = None
        self.ground_z_source = "fallback_param"
        self.body_height = float(get("body_height_m"))
        self.body_to_ground = float(get("body_to_ground_m"))
        self.body_pose_topic = str(get("body_pose_topic"))
        self.body_pose_timeout = float(get("body_pose_timeout_s"))
        self.last_body_pose_monotonic = 0.0
        self.voxel = float(get("voxel_size_m"))
        self.cluster_cell = float(get("cluster_cell_m"))
        self.min_points = int(get("min_cluster_points"))
        self.max_points = int(get("max_points"))
        self.track_timeout = float(get("track_timeout_s"))
        self.association_distance = float(get("association_distance_m"))
        self.max_cloud_age = float(get("max_cloud_age_s"))
        self.last_cloud_stamp_ns = 0
        self.rejected_cloud_stamp_count = 0
        if not (
            self.map_frame == "map" and math.isfinite(self.ground_z_fallback)
            and 0.5 <= self.body_height <= 1.5
            and 0.4 <= self.body_to_ground <= 1.2
            and 0.1 <= self.body_pose_timeout <= 5.0
            and 0.1 <= self.voxel <= 1.0
            and 0.1 <= self.cluster_cell <= 1.0
            and 3 <= self.min_points <= 100
            and 100 <= self.max_points <= 300000
            and 0.2 <= self.track_timeout <= 5.0
            and 0.2 <= self.association_distance <= 3.0
            and 0.1 <= self.max_cloud_age <= 5.0
        ):
            raise ValueError("dynamic obstacle tracker parameters outside bounds")

        self.static_voxels = set()
        self.static_ready = False
        self.tracks = {}
        self.next_track_id = 1
        self.cloud_count = 0
        self.cluster_count = 0
        self.last_candidate_count = 0
        self.last_static_match_count = 0
        self.last_error = ""

        static_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            PointCloud2, str(get("static_topic")), self.on_static, static_qos)
        self.create_subscription(
            Odometry, self.body_pose_topic, self.on_body_pose, qos_profile_sensor_data)
        self.create_subscription(
            PointCloud2, str(get("cloud_topic")), self.on_cloud, qos_profile_sensor_data)
        self.candidate_pub = self.create_publisher(
            PointCloud2, "/n01/live_navigation/dynamic_obstacle_candidates", qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(
            MarkerArray, "/n01/live_navigation/dynamic_obstacle_tracks", 10)
        self.diag_pub = self.create_publisher(
            String, "/n01/live_navigation/dynamic_obstacle_status", 10)
        self.create_timer(0.2, self.expire_tracks)

    def _voxel_keys(self, points):
        keys = np.floor(np.asarray(points) / self.voxel).astype(np.int64)
        return [tuple(int(v) for v in row) for row in keys]

    def on_static(self, msg):
        if self.static_ready and not self.reference_updates_enabled:
            return
        if msg.header.frame_id.lstrip("/") != self.map_frame:
            self.last_error = "static_map_frame_mismatch"
            return
        try:
            points = decode_pointcloud_xyz(msg, 2000000, None)
            self.static_voxels = set(self._voxel_keys(points))
            self.static_ready = bool(self.static_voxels)
            self.last_error = ""
        except (ValueError, OverflowError) as exc:
            self.static_ready = False
            self.last_error = str(exc)

    @staticmethod
    def _cloud_message(points, header):
        pts = np.asarray(points, dtype="<f4").reshape((-1, 3))
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = int(pts.shape[0])
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * msg.width
        msg.is_dense = True
        msg.data = pts.tobytes(order="C")
        return msg

    def _associate(self, clusters, now, cloud_stamp_ns=None):
        """Associate clusters and estimate velocity from sensor, not callback, time."""
        assigned = set()
        active = {}
        stamp_ns = int(cloud_stamp_ns or 0)
        stamp_s = stamp_ns / 1e9 if stamp_ns > 0 else None
        for cluster in clusters:
            centroid = np.mean(cluster, axis=0)
            best_id, best_distance = None, self.association_distance
            for track_id, track in self.tracks.items():
                if track_id in assigned or now - track["last_seen"] > self.track_timeout:
                    continue
                distance = float(np.linalg.norm(centroid[:2] - track["centroid"][:2]))
                if distance < best_distance:
                    best_id, best_distance = track_id, distance
            if best_id is None:
                best_id = self.next_track_id
                self.next_track_id += 1
                velocity = [0.0, 0.0, 0.0]
                velocity_valid = False
                hits = 1
                origin_centroid = centroid.copy()
            else:
                old = self.tracks[best_id]
                hits = int(old.get("hits", 1)) + 1
                origin_centroid = old.get("origin_centroid", old["centroid"])
                previous_stamp_s = old.get("last_stamp_s")
                if stamp_s is not None and previous_stamp_s is not None:
                    measured, raw_valid = estimate_velocity(
                        (old["centroid"], previous_stamp_s),
                        (centroid, stamp_s),
                        max_speed=3.0,
                    )
                    if raw_valid:
                        old_v = old.get("velocity", [0.0, 0.0, 0.0])
                        alpha = 0.35 if hits > 2 else 0.6
                        velocity = [
                            (1.0 - alpha) * float(old_v[0]) + alpha * float(measured[0]),
                            (1.0 - alpha) * float(old_v[1]) + alpha * float(measured[1]),
                            (1.0 - alpha) * float(old_v[2]) + alpha * float(measured[2]),
                        ]
                        disp_xy = float(np.linalg.norm(centroid[:2] - origin_centroid[:2]))
                        # Phase 4.6.20 Distance-Adaptive Dynamic Confirmation:
                        # Close clusters (1 m -> 0.18 m) react fast; distant sparse clusters
                        # (5.5 m -> 0.36 m) require larger displacement to reject LiDAR jitter.
                        r_m = (
                            float(np.hypot(centroid[0] - self.body_xy[0], centroid[1] - self.body_xy[1]))
                            if self.body_xy is not None
                            else 1.0
                        )
                        min_disp = min(0.36, max(0.14, 0.14 + 0.04 * r_m))
                        velocity_valid = (hits >= 3 and disp_xy >= min_disp)
                    else:
                        velocity = [0.0, 0.0, 0.0]
                        velocity_valid = False
                else:
                    velocity = [0.0, 0.0, 0.0]
                    velocity_valid = False
            assigned.add(best_id)
            active[best_id] = {
                "centroid": centroid,
                "origin_centroid": origin_centroid,
                "hits": hits,
                "minimum": np.min(cluster, axis=0),
                "maximum": np.max(cluster, axis=0),
                "velocity": velocity,
                "velocity_valid": bool(velocity_valid),
                "last_stamp_s": stamp_s,
                "last_seen": now,
                "points": int(cluster.shape[0]),
            }
        expired = {
            track_id for track_id, track in self.tracks.items()
            if now - track["last_seen"] > self.track_timeout
        }
        for track_id, track in self.tracks.items():
            if track_id not in assigned and track_id not in expired:
                active[track_id] = track
        self.tracks = active
        return expired

    def expire_tracks(self):
        now = time.monotonic()
        expired = {
            track_id for track_id, track in self.tracks.items()
            if now - track["last_seen"] > self.track_timeout
        }
        if expired:
            self.tracks = {
                track_id: track for track_id, track in self.tracks.items()
                if track_id not in expired
            }
            self._publish_markers(self.get_clock().now().to_msg(), expired)

    def _publish_markers(self, stamp, expired):
        array = MarkerArray()
        for track_id in sorted(expired):
            for marker_id, namespace in (
                (track_id, "n01_dynamic_candidates"),
                (track_id + 100000, "n01_dynamic_candidates_labels"),
            ):
                marker = Marker()
                marker.header.frame_id = self.map_frame
                marker.header.stamp = stamp
                marker.ns = namespace
                marker.id = marker_id
                marker.action = Marker.DELETE
                array.markers.append(marker)
        for track_id, track in sorted(self.tracks.items()):
            center = track["centroid"]
            extent = np.maximum(track["maximum"] - track["minimum"], 0.15)
            cube = Marker()
            cube.header.frame_id = self.map_frame
            cube.header.stamp = stamp
            cube.ns = "n01_dynamic_candidates"
            cube.id = track_id
            cube.type = Marker.CUBE
            cube.action = Marker.ADD
            cube.pose.orientation.w = 1.0
            cube.pose.position.x, cube.pose.position.y, cube.pose.position.z = map(float, center)
            cube.scale.x, cube.scale.y, cube.scale.z = map(float, extent)
            cube.color.r, cube.color.g, cube.color.b, cube.color.a = 1.0, 0.25, 0.05, 0.55
            array.markers.append(cube)

            label = Marker()
            label.header = cube.header
            label.ns = cube.ns + "_labels"
            label.id = track_id + 100000
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.orientation.w = 1.0
            label.pose.position.x = float(center[0])
            label.pose.position.y = float(center[1])
            label.pose.position.z = float(track["maximum"][2] + 0.25)
            label.scale.z = 0.20
            label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 1.0, 1.0, 0.9
            label.text = "candidate %d" % track_id
            array.markers.append(label)
        self.marker_pub.publish(array)

    def _reject_cloud_stamp(self, msg, reason, age_s):
        self.rejected_cloud_stamp_count += 1
        self.last_error = reason
        self.candidate_pub.publish(self._cloud_message(np.empty((0, 3)), msg.header))
        stamp_ns = (
            int(msg.header.stamp.sec) * 1000000000
            + int(msg.header.stamp.nanosec))
        status = (
            "OUT_OF_ORDER_CLOUD" if reason == "cloud_stamp_not_monotonic"
            else "STALE_CLOUD" if reason in (
                "cloud_stamp_stale", "cloud_stamp_in_future")
            else "INVALID_CLOUD_STAMP"
        )
        self.diag_pub.publish(String(data=json.dumps({
            "schema": "n01.dynamic_obstacle_status.v1",
            "status": status,
            "reason": reason,
            "cloud_stamp_ns": stamp_ns,
            "cloud_stamp_age_s": age_s,
            "max_cloud_age_s": self.max_cloud_age,
            "rejected_cloud_stamp_count": self.rejected_cloud_stamp_count,
            "visualization_only": True,
            "planner_input": "unfiltered /cloud remains connected directly to native SCAN",
            "actuator_output": "DISABLED",
            "safety_authorization": "NEVER",
        }, sort_keys=True)))

    def on_body_pose(self, msg):
        """Track the physical local ground from map<-base_link and the leg height."""
        if str(msg.header.frame_id).lstrip("/") != self.map_frame:
            return
        ground_z = ground_z_from_body_pose(
            msg.pose.pose.position.z, self.body_to_ground)
        if ground_z is None:
            return
        self.ground_z_body_pose = ground_z
        self.body_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        self.last_body_pose_monotonic = time.monotonic()

    def _active_ground_z(self):
        if getattr(self, 'use_map_ground_plane', False):
            self.ground_z = self.ground_z_fallback
            self.ground_z_source = 'map_plane'
            return self.ground_z
        now = time.monotonic()
        if (self.ground_z_body_pose is not None
                and now - self.last_body_pose_monotonic <= self.body_pose_timeout):
            self.ground_z = self.ground_z_body_pose
            self.ground_z_source = "body_pose"
        else:
            self.ground_z = self.ground_z_fallback
            self.ground_z_source = "fallback_param"
        return self.ground_z

    def on_cloud(self, msg):
        self.cloud_count += 1
        if msg.header.frame_id.lstrip("/") != self.map_frame:
            self.last_error = "live_cloud_frame_mismatch"
            self.diag_pub.publish(String(data=json.dumps({
                "schema": "n01.dynamic_obstacle_status.v1",
                "status": "INVALID_CLOUD_FRAME",
                "reason": self.last_error,
                "cloud_frame": msg.header.frame_id,
                "expected_frame": self.map_frame,
                "visualization_only": True,
                "actuator_output": "DISABLED",
                "safety_authorization": "NEVER",
            }, sort_keys=True)))
            return
        cloud_stamp_ns = (
            int(msg.header.stamp.sec) * 1000000000
            + int(msg.header.stamp.nanosec))
        stamp_ok, stamp_reason, stamp_age_s = sensor_cloud_stamp_gate(
            cloud_stamp_ns,
            self.get_clock().now().nanoseconds,
            self.max_cloud_age,
            self.last_cloud_stamp_ns or None,
        )
        if not stamp_ok:
            self._reject_cloud_stamp(msg, stamp_reason, stamp_age_s)
            return
        self.last_cloud_stamp_ns = cloud_stamp_ns
        if not self.static_ready:
            self.candidate_pub.publish(self._cloud_message(np.empty((0, 3)), msg.header))
            delete_all = MarkerArray()
            clear_marker = Marker()
            clear_marker.header.frame_id = self.map_frame
            clear_marker.header.stamp = msg.header.stamp
            clear_marker.action = Marker.DELETEALL
            delete_all.markers.append(clear_marker)
            self.marker_pub.publish(delete_all)
            self.tracks.clear()
            self.diag_pub.publish(String(data=json.dumps({
                "schema": "n01.dynamic_obstacle_status.v1",
                "status": "WAITING_STATIC_MAP",
                "cloud_stamp_ns": cloud_stamp_ns,
                "cloud_stamp_age_s": stamp_age_s,
                "visualization_only": True,
                "planner_input": "unfiltered /cloud remains connected directly to native SCAN",
                "actuator_output": "DISABLED",
                "safety_authorization": "NEVER",
            }, sort_keys=True)))
            return
        try:
            # Coordinates are already in the global map frame; a radial
            # sensor-range filter around (0,0,0) would incorrectly clip distant map areas.
            points = decode_pointcloud_xyz(msg, self.max_points, None)
        except (ValueError, OverflowError) as exc:
            self.last_error = str(exc)
            self.diag_pub.publish(String(data=json.dumps({
                "schema": "n01.dynamic_obstacle_status.v1",
                "status": "INVALID_CLOUD",
                "reason": self.last_error,
                "cloud_frame": self.map_frame,
                "cloud_stamp_ns": (
                    int(msg.header.stamp.sec) * 1000000000
                    + int(msg.header.stamp.nanosec)),
                "visualization_only": True,
                "planner_input": "unfiltered /cloud remains connected directly to native SCAN",
                "actuator_output": "DISABLED",
                "safety_authorization": "NEVER",
            }, sort_keys=True)))
            return
        ground_z = self._active_ground_z()
        band, z_bounds = ground_plane_height_band(
            points, ground_z, self.body_height,
            self.ground_slope_x if self.use_map_ground_plane else 0.0,
            self.ground_slope_y if self.use_map_ground_plane else 0.0)
        keys = self._voxel_keys(band)
        unmatched_mask = np.fromiter(
            (key not in self.static_voxels for key in keys),
            dtype=np.bool_, count=len(keys))
        candidates = band[unmatched_mask]
        self.last_static_match_count = int(len(band) - len(candidates))
        self.last_candidate_count = int(len(candidates))
        self.candidate_pub.publish(self._cloud_message(candidates, msg.header))

        clusters = cluster_xy_points(
            candidates, self.cluster_cell, self.min_points, max_clusters=64)
        now = time.monotonic()
        expired = self._associate(clusters, now, cloud_stamp_ns)
        self.cluster_count = len(clusters)
        self._publish_markers(msg.header.stamp, expired)
        self.last_error = ""
        summary = {
            "schema": "n01.dynamic_obstacle_status.v1",
            "status": "CANDIDATES_AVAILABLE" if clusters else "NO_UNMATCHED_CLUSTERS",
            "cloud_frame": self.map_frame,
            "cloud_stamp_ns": cloud_stamp_ns,
            "cloud_stamp_age_s": stamp_age_s,
            "max_cloud_age_s": self.max_cloud_age,
            "rejected_cloud_stamp_count": self.rejected_cloud_stamp_count,
            "z_band_map_m": z_bounds,
            "z_band_semantics": "spatial_bounds_of_local_floor_relative_band",
            "ground_z_map_m": ground_z,
            "ground_z_source": self.ground_z_source,
            "body_to_ground_m": self.body_to_ground,
            "static_voxel_size_m": self.voxel,
            "candidate_voxel_match": "exact_coarse_voxel_match",
            "static_matched_points": self.last_static_match_count,
            "unmatched_candidate_points": self.last_candidate_count,
            "cluster_count": self.cluster_count,
            "tracks": [
                {
                    "id": int(track_id),
                    "centroid_map": track["centroid"].tolist(),
                    "minimum_map": track["minimum"].tolist(),
                    "maximum_map": track["maximum"].tolist(),
                    "velocity_map_mps": track["velocity"],
                    "velocity_valid": bool(
                        track.get("velocity_valid", False)
                        and now - track["last_seen"] <= 0.30),
                    "track_age_s": max(0.0, now - track["last_seen"]),
                    "points": track["points"],
                }
                for track_id, track in sorted(self.tracks.items())
            ],
            "visualization_only": True,
            "planner_input": "raw /cloud remains connected directly to native SCAN",
            "actuator_output": "DISABLED",
            "safety_authorization": "NEVER",
        }
        self.diag_pub.publish(String(data=json.dumps(summary, sort_keys=True)))


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstacleTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
