# -*- coding: utf-8 -*-
"""Single source of truth for N-01 SLAM GUI paths, thresholds, and constants.

All workspace paths resolve relative to this repository (or environment
overrides such as N01_WORKSPACE_DIR / N01_RUNTIME_DIR / N01_SLAM_DATA_DIR /
SLAM_ROSK) rather than hardcoding user home paths.  Relocalization fitness
threshold is read directly from config/n01_localization_lite.yaml so the GUI
and localization node never drift out of sync.
"""

from __future__ import annotations

import os
import re
from pathlib import Path

APP_DIR = Path(__file__).resolve().parent
REPO_ROOT = APP_DIR.parents[1]
WORKSPACE_DIR = Path(
    os.path.abspath(
        os.path.expanduser(
            os.environ.get("N01_WORKSPACE_DIR", str(REPO_ROOT.parent))
        )
    )
)
RUNTIME_DIR = Path(
    os.path.abspath(
        os.path.expanduser(
            os.environ.get(
                "N01_RUNTIME_DIR",
                os.environ.get("N01_RUNTIME_ROOT", str(WORKSPACE_DIR / "n01_runtime")),
            )
        )
    )
)
SLAM_DATA_DIR = Path(
    os.path.abspath(
        os.path.expanduser(
            os.environ.get("N01_SLAM_DATA_DIR", str(WORKSPACE_DIR / "slam_data"))
        )
    )
)
SLAM_MAPS_DIR = SLAM_DATA_DIR / "maps"
OCCUPANCY_GRID_DIR = SLAM_DATA_DIR / "occupancy_grid_maps"

NAV_REPO = os.path.abspath(
    os.path.expanduser(os.environ.get("N01_NAV_REPO", str(REPO_ROOT)))
)
NAV_ENTRY = os.path.join(NAV_REPO, "scripts", "n01_navigation.sh")
STATIC_TF_PARAMS = os.path.join(NAV_REPO, "config", "n01_static_tf_params.yaml")
GUI_CONFIG_DIR = str(APP_DIR / "config")
LOCALIZATION_PARAMS = os.path.join(GUI_CONFIG_DIR, "n01_localization_lite.yaml")
MAPPING_PARAMS = os.path.join(GUI_CONFIG_DIR, "n01_mapping_lite.yaml")
NAV_RVIZ_CONFIG = os.path.join(
    NAV_REPO, "src", "n01_live_navigation", "rviz", "n01_live_navigation.rviz"
)
GUARD_SCRIPT = str(APP_DIR / "tools" / "desk_guard.py")


def detect_rosk() -> str:
    """Resolve slam3d release root from $SLAM_ROSK, AMENT_PREFIX_PATH, or workspace."""
    env = os.environ.get("SLAM_ROSK", "").strip()
    if env:
        return env.rstrip("/")
    tail = "/install/hivecore_slam3d_lite_console"
    for p in os.environ.get("AMENT_PREFIX_PATH", "").split(":"):
        if p.endswith(tail):
            return p[: -len(tail)]
    return str(WORKSPACE_DIR / "slam3d_20261207")


ROSK = detect_rosk()


def has_rosk_prefix(rosk: str | None = None) -> bool:
    """True when AMENT_PREFIX_PATH contains packages from the selected release."""
    root = os.path.join(rosk or ROSK, "install").rstrip("/") + "/"
    return any(
        prefix.startswith(root)
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(":")
        if prefix
    )


def load_yaml_scalar(yaml_path: str | Path, key: str, default):
    """Read a scalar key from a ROS 2 YAML without external PyYAML dependency."""
    try:
        text = Path(yaml_path).read_text(encoding="utf-8")
    except OSError:
        return default
    pattern = re.compile(rf"^\s*{re.escape(key)}\s*:\s*([^\n#]+)", re.MULTILINE)
    m = pattern.search(text)
    if not m:
        return default
    raw = m.group(1).strip().strip('"').strip("'")
    if isinstance(default, float):
        try:
            return float(raw)
        except ValueError:
            return default
    if isinstance(default, int):
        try:
            return int(raw)
        except ValueError:
            return default
    return raw or default


def load_fitness_threshold(yaml_path: str | Path = LOCALIZATION_PARAMS,
                           default: float = 0.080) -> float:
    """Single source of truth for relocalization fitness threshold."""
    val = load_yaml_scalar(yaml_path, "reloc_fitness_score_threshold", default)
    return val if isinstance(val, float) and 0.0 < val <= 1.0 else default


MAX_PTS_VIEW = 6000          # 每帧下采样显示点数
TRAIL_MAX = 400              # 轨迹保留点数
LOC_NODE = "/localization_lite_node"
MAP_NODE = "/mapping_lite_node"
BACKEND_VENDOR = "甲方 SLAM3D Lite"
BACKEND_FAST_LIO = "自部署 FAST-LIO2"
BACKEND_OPTIONS = [BACKEND_VENDOR, BACKEND_FAST_LIO]
DEFAULT_FAST_LIO_MAP = str(RUNTIME_DIR / "slam" / "fast_lio_map.pcd")
DEFAULT_MAP_PATH = str(
    load_yaml_scalar(
        LOCALIZATION_PARAMS,
        "map_path",
        str(SLAM_MAPS_DIR / "mapping_lite_20261109_140536_087.pcd"),
    )
)
INITIAL_POSE_TOPIC = "/initialpose"
GOAL_TOPIC = "/move_base_simple/goal"
GLOBAL_PATH_TOPIC = "/planning/global_path"
LOCAL_PATH_TOPIC = "/n01/navigation/path"

# Mapping and its replay bag are one lifecycle: one start, one close.
MAPPING_BAG_DIR = os.path.abspath(
    os.path.expanduser(
        os.environ.get("N01_MAPPING_BAG_DIR", str(SLAM_DATA_DIR / "bags"))
    )
)
_DEFAULT_BAG_TOPICS = (
    "/livox/lidar", "/livox/imu", "/livox/lidar/geo_filtered",
    "/imu/data", "/imu/rpy/filtered", "/odom",
    "/tf", "/tf_static", "/robot_pose",
    "/mapping_status", "/cloud_map",
    "/n01/fast_lio/odometry", "/n01/fast_lio/path",
    "/n01/fast_lio/map_alignment",
    "/n01/fast_lio/relocalization_status",
    "/n01/vendor_mapping/pose_raw", "/n01/localization/pose",
    "/n01/ground_reference/pose", "/n01/ground_reference/status", "/joint_states",
)
MAPPING_BAG_TOPICS = (
    tuple(
        item.strip()
        for item in os.environ.get(
            "N01_MAPPING_BAG_TOPICS", ",".join(_DEFAULT_BAG_TOPICS)
        ).split(",")
        if item.strip()
    )
    or _DEFAULT_BAG_TOPICS
)

FITNESS_THRESHOLD = load_fitness_threshold()
GRID_RES = 0.08
GRID_IMAGE_PX = 560
GROUND_CLEARANCE_M = 0.06
_GRID_MIN_INTERVAL_S = 0.30
GRID_MAX_N = 600

# 会话配色（dark 面）
COL_IDLE = "#8a8a85"
COL_RELOC = "#c98500"
COL_TRACK = "#199e70"
COL_MAP = "#9ec5f4"
COL_OK = "#199e70"
COL_WARN = "#c98500"
COL_ERR = "#e66767"
ACCENT = "#d95926"
TRAIL_C = "#c3c2b7"
SURFACE = "#1a1a19"
TEXT = "#f0efec"
MUTED = "#9a9a92"
GRID = "#2a2a28"

LOC_SRV_DESC = {
    "load_map": "重新读取 map_path 参数并加载地图（成功后回重定位）",
    "activate_localization": "激活定位：空闲 → 重定位",
    "deactivate_localization": "停用定位：不再发布位姿 / TF / 地图",
    "enter_tracking": "进入追踪（先确认重定位已收敛）",
    "enter_relocalization": "回到重定位（保留位姿板）",
}
MAP_SRV_DESC = {
    "activate_mapping": "开始建图（从零开始）",
    "deactivate_mapping": "结束建图：保存 PCD、停止录包、清空内存",
    "save_map": "保存地图快照（不停止录包）",
}

TOPICS_DEF = [
    ("/loc_status", "hivecore_slam3d_lite_localization/msg/LocStatus", "订阅",
     "定位会话 / 地图 / 收敛状态"),
    ("/robot_pose", "nav_msgs/msg/Odometry", "订阅", "map 下的定位位姿（仅活动会话）"),
    ("/body_pose", "nav_msgs/msg/Odometry", "订阅", "导航输入（定位适配 + 运动补偿）"),
    ("/localization_map", "sensor_msgs/msg/PointCloud2", "订阅", "已加载 PCD（2s/次，体素 0.2m）"),
    ("/mapping_status", "hivecore_slam3d_lite_mapping/msg/MappingStatus", "订阅", "建图会话 idle | mapping"),
    ("/cloud_map", "sensor_msgs/msg/PointCloud2", "订阅", "建图累计点云（2s/次）"),
    ("/livox/lidar/geo_filtered", "sensor_msgs/msg/PointCloud2", "订阅", "SLAM 输入云（判断上游存活）"),
    ("/initialpose", "geometry_msgs/msg/PoseWithCovarianceStamped", "发布", "仅重定位会话接受"),
]
SERVICES_DEF = [
    (LOC_NODE + "/load_map", "std_srvs/srv/Trigger"),
    (LOC_NODE + "/activate_localization", "std_srvs/srv/Trigger"),
    (LOC_NODE + "/deactivate_localization", "std_srvs/srv/Trigger"),
    (LOC_NODE + "/enter_tracking", "std_srvs/srv/Trigger"),
    (LOC_NODE + "/enter_relocalization", "std_srvs/srv/Trigger"),
    (MAP_NODE + "/activate_mapping", "std_srvs/srv/Trigger"),
    (MAP_NODE + "/deactivate_mapping", "std_srvs/srv/Trigger"),
    (MAP_NODE + "/save_map", "std_srvs/srv/Trigger"),
]

SEVERITY = {"info": "INFO", "ok": " OK ", "warn": "WARN", "err": "ERR "}

NODE_EXEC_HINTS: dict[str, tuple[str, ...]] = {
    "n01_ground_reference": ("n01_ground_reference",),
    "localization_lite_node": ("localization_lite_node",),
    "mapping_lite_node": ("mapping_lite_node",),
    "complementary_filter_gain_node": ("complementary_filter_node",),
    "lidar_cloud_preprocess_node": ("lidar_cloud_preprocess_node",),
    "lidar_cloud_geometric_filter_z_node": ("lidar_cloud_geometric_filter_node",),
    "static_tf_publisher_node": ("static_tf_publisher_node",),
    "robot_state_publisher": ("mount_tf_publisher_node", "robot_state_publisher"),
    "vis_world_localization": ("vis_world_localization",),
    "vis_world_mapping": ("vis_world_mapping",),
    "foxglove_bridge": ("foxglove_bridge",),
    "livox_lidar_publisher": ("livox_ros_driver2_node",),
    "scan_planner_node": ("scan_planner_node",),
    "n01_navigation_controller": ("n01_navigation_controller",),
    "n01_hive2_trajectory_monitor": ("n01_hive2_trajectory_monitor",),
    "n01_live_scan_goal_gate": ("n01_live_scan_goal_gate",),
    "n01_static_map": ("static_map_node",),
    "n01_robot_footprint": ("n01_robot_footprint",),
    "n01_environment_display": ("n01_environment_display",),
    "n01_live_scan_bridge": ("live_scan_bridge",),
    "n01_localization_adapter": ("n01_localization_adapter",),
}

_PROC_DENY = (
    "/opt/hivecore", "livox", "chassis", "controller_manager", "hive2_leg",
    "legs_", "joy_", "battery", "wheel", "ethercat", "motor", "lpms",
    "person_follow", "steer_drive", "slam_lite_gui",
)

CENSUS_TOPICS = (
    "/n01/fast_lio/map", "/n01/fast_lio/reference_map",
    "/n01/fast_lio/cloud_registered_body", "/n01/fast_lio/relocalization_status",
    "/cmd_vel",
    "/imu/data", "/imu/rpy/filtered", "/livox/imu", "/livox/lidar",
    "/livox/lidar/geo_filtered",
    "/odom", "/loc_status", "/robot_pose", "/localization_map", "/cloud_map",
    "/mapping_status", "/n01/localization/pose", "/n01/localization/status",
    "/cloud", "/body_pose", "/planning/global_path",
    "/n01/live_navigation/hive2_candidate_path",
    "/n01/live_navigation/readiness", "/grid_map/static_occupancy",
    "/grid_map/occupancy",
    "/tf_static",
)

DESK_CHAIN_NODES = (
    "/complementary_filter_gain_node", "/lidar_cloud_preprocess_node",
    "/static_tf_publisher_node", "/robot_state_publisher",
    "/n01_ground_reference", "/n01_localization_adapter",
    "/n01_mapping_scan_sampler",
)

FAST_LIO_NODES = (
    "/n01/fast_lio/mapping", "/n01_fast_lio_relocalizer",
    "/n01_fast_lio_pose_adapter",
)

UNMANAGED_HINTS: tuple[str, ...] = tuple(
    dict.fromkeys(
        [h for hints in NODE_EXEC_HINTS.values() for h in hints]
        + ["localization_lite_desk.launch.py", "mapping_lite_desk.launch.py", "desk_guard.py"]
    )
)
