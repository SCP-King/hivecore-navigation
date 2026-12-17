"""Backend contracts and runtime selection for SLAM."""
from dataclasses import dataclass
from typing import Literal

from gui_config import FITNESS_THRESHOLD


@dataclass(frozen=True)
class BackendProfile:
    id: Literal["vendor", "fast_lio"]
    label: str
    metric_name: Literal["fitness", "RMSE"]
    metric_unit: Literal["", " m"]
    convergence_threshold: float
    has_vendor_services: bool
    input_cloud_topic: str
    input_cloud_producer: str
    mapping_cloud_topic: str
    loc_map_topic: str
    loc_status_key: str
    loc_nodes: tuple[str, ...]
    map_nodes: tuple[str, ...]


VENDOR_PROFILE = BackendProfile(
    "vendor", "Vendor SLAM3D Lite", "fitness", "", FITNESS_THRESHOLD, True,
    "/livox/lidar/geo_filtered", "lidar_cloud_preprocess_node",
    "/cloud_map", "/localization_map", "loc_status",
    ("/localization_lite_node",), ("/mapping_lite_node",))
FAST_LIO_PROFILE = BackendProfile(
    "fast_lio", "Custom FAST-LIO2", "RMSE", " m", 0.075, False,
    "/n01/fast_lio/cloud_registered_body", "/n01/fast_lio/mapping",
    "/n01/fast_lio/map", "/n01/fast_lio/reference_map", "fast_lio_relocalization",
    ("/n01_fast_lio_relocalizer", "/n01_fast_lio_pose_adapter"),
    ("/n01/fast_lio/mapping",))
_FAST_STATUS = "/n01/fast_lio/relocalization_status"


def profile_for(backend_id: str) -> BackendProfile:
    return FAST_LIO_PROFILE if backend_id == "fast_lio" else VENDOR_PROFILE


def resolve_runtime_backend(desk_mode, desk_running, node_names, fast_reloc_fresh,
                            vendor_loc_up, vendor_map_up, selected_backend="vendor") -> str:
    if desk_running:
        if desk_mode in ("fast_lio_loc", "fast_lio_mapping"):
            return "fast_lio"
        if desk_mode in ("loc", "mapping"):
            return "vendor"
    names = set(node_names)
    if fast_reloc_fresh or names.intersection(FAST_LIO_PROFILE.loc_nodes + FAST_LIO_PROFILE.map_nodes):
        return "fast_lio"
    if vendor_loc_up or vendor_map_up or names.intersection(VENDOR_PROFILE.loc_nodes + VENDOR_PROFILE.map_nodes):
        return "vendor"
    return profile_for(selected_backend).id


def chain_columns_for(backend_id: str, session_mode: str, vendor_columns) -> list:
    p = profile_for(backend_id)
    if p.has_vendor_services:
        return vendor_columns
    sensors = ("传感器", [
        ("LiDAR", "/livox/lidar", "livox_lidar", "livox_lidar_publisher"),
        ("IMU", "/livox/imu", "livox_imu", "livox_lidar_publisher"),
        ("底盘里程计", "/odom", "odom", "chassis_controller")])
    scan = (p.input_cloud_topic, "input_cloud", p.input_cloud_producer)
    tf = ("静态 TF", None, None, "n01_fast_lio_tf_lidar_imu")
    pose = ("robot_pose", "/robot_pose", "pose", "n01_fast_lio_pose_adapter")
    if session_mode == "mapping":
        return [sensors, ("自研建图", [
            ("实时点云", *scan),
            ("地图点云", p.mapping_cloud_topic, "cloud_map", p.input_cloud_producer), tf]),
            ("建图位姿", [pose, ("mapping_status", "/mapping_status", "mapping_status",
                                "n01_fast_lio_pose_adapter")])]
    downstream = {"定位适配层", "导航桥接", "规划与控制", "导航输入桥接", "规划"}
    return [sensors, ("FAST-LIO2 前端", [("体素扫描", *scan), tf]),
            ("自研定位", [("PCD 地图", None, "map_loaded", None),
                        ("重定位状态", _FAST_STATUS, p.loc_status_key, "n01_fast_lio_relocalizer"),
                        pose]),
            *(col for col in vendor_columns if col[0] in downstream)]


def diagnostic_topic_pairs(backend_id: str, session_mode: str) -> list[tuple[str, str]]:
    p = profile_for(backend_id)
    pairs = [("/robot_pose", "pose"), (p.input_cloud_topic, "input_cloud")]
    if session_mode != "localization":
        pairs.extend([("/mapping_status", "mapping_status"), (p.mapping_cloud_topic, "cloud_map")])
    if session_mode != "mapping":
        pairs.extend([("/loc_status" if p.has_vendor_services else _FAST_STATUS, p.loc_status_key),
                      (p.loc_map_topic, "loc_map"),
                      ("/n01/live_navigation/navigation_ready", "nav_ready"),
                      ("/n01/live_navigation/goal_gate_status", "goal_status"),
                      ("/n01/live_navigation/system_health", "nav_health")])
    return pairs


def required_census_topics(backend_id: str, session_mode: str) -> tuple[str, ...]:
    if session_mode not in ("mapping", "localization"):
        return ()
    common = ("/livox/lidar", "/livox/imu", "/odom", "/tf_static")
    if profile_for(backend_id).has_vendor_services:
        common += ("/imu/data", "/imu/rpy/filtered")
    return common + tuple(topic for topic, key in diagnostic_topic_pairs(backend_id, session_mode)
                          if key not in ("nav_ready", "goal_status", "nav_health"))


def format_metric(profile: BackendProfile, value: float, precision: int = 4) -> str:
    unit = profile.metric_unit
    return (f"{profile.metric_name}={value:.{precision}f}{unit} / "
            f"阈值 {profile.convergence_threshold:g}{unit}")
