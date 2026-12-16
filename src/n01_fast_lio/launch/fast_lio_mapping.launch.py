from pathlib import Path
import math
import os
import re
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _prepare_map_output(context):
    map_path = os.path.expanduser(
        LaunchConfiguration("map_file_path").perform(context))
    parent = Path(map_path).resolve().parent
    parent.mkdir(parents=True, exist_ok=True)
    return []


def _load_lidar_imu_rpy():
    """Load the Hive2 lidar->IMU calibration, retaining exact safe fallbacks."""
    calibrated_deg = (-0.838236, 10.326584, 0.0)
    candidates = [Path.cwd() / "config" / "n01_static_tf_params.yaml"]
    for parent in Path(__file__).resolve().parents:
        candidates.append(parent / "config" / "n01_static_tf_params.yaml")

    for config_path in candidates:
        if not config_path.is_file():
            continue
        try:
            text = config_path.read_text(encoding="utf-8")
            match = re.search(
                r"(?ms)^\s{4}lidar_imu:\s*$\n(?P<body>.*?)(?=^\s{4}\S|\Z)",
                text,
            )
            if not match:
                continue
            values = {}
            for key in ("roll", "pitch", "yaw"):
                value = re.search(
                    rf"(?m)^\s{{6}}{key}:\s*([-+0-9.eE]+)\s*$",
                    match.group("body"),
                )
                if not value:
                    raise ValueError(f"missing lidar_imu.{key}")
                values[key] = float(value.group(1))
            return tuple(math.radians(values[key]) for key in ("roll", "pitch", "yaw"))
        except (OSError, ValueError):
            continue

    return tuple(math.radians(value) for value in calibrated_deg)


def generate_launch_description():
    lidar_imu_roll, lidar_imu_pitch, lidar_imu_yaw = _load_lidar_imu_rpy()
    config = PathJoinSubstitution([
        FindPackageShare("n01_fast_lio"), "config", "hive2_mid360.yaml"
    ])
    rviz_config = PathJoinSubstitution([
        FindPackageShare("n01_fast_lio"), "rviz", "fast_lio.rviz"
    ])

    core_cpu = os.environ.get('N01_LOC_CORE_CPU_SET') or ('0-1' if (os.cpu_count() or 1) >= 8 else '')
    # Humble concatenates prefix substitutions before splitting the command.
    prefix = ['taskset -c ', core_cpu] if core_cpu and shutil.which('taskset') else None
    threads = '1' if len(set(core_cpu.replace('-', ',').split(','))) == 1 else '2'
    core_env = {'OMP_NUM_THREADS': threads} if prefix else {}
    fast_lio = Node(
        prefix=prefix, additional_env=core_env,
        package="fast_lio",
        executable="fastlio_mapping",
        namespace="/n01/fast_lio",
        name="mapping",
        output="screen",
        parameters=[
            config,
            {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool),
                "map_file_path": LaunchConfiguration("map_file_path"),
                "publish.map_en": ParameterValue(
                    LaunchConfiguration("publish_map"), value_type=bool),
                "pcd_save.pcd_save_en": ParameterValue(
                    LaunchConfiguration("pcd_save_en"), value_type=bool),
                "publish.path_en": ParameterValue(
                    LaunchConfiguration("publish_path"), value_type=bool),
                "filter_size_surf": ParameterValue(
                    LaunchConfiguration("filter_size_surf"), value_type=float),
                "common.publish_tf": False,
                "common.map_frame_id": LaunchConfiguration("map_frame_id"),
                "common.imu_frame_id": "imu_link",
            },
        ],
        # Upstream uses absolute topic names. Remap every output into an
        # N-01-only namespace; raw Livox input topics are read-only/shared.
        remappings=[
            ("/Odometry", "/n01/fast_lio/odometry"),
            ("/path", "/n01/fast_lio/path"),
            ("/cloud_registered", "/n01/fast_lio/cloud_registered"),
            ("/cloud_registered_body", "/n01/fast_lio/cloud_registered_body"),
            ("/cloud_effected", "/n01/fast_lio/cloud_effected"),
            ("/Laser_map", "/n01/fast_lio/map"),
        ],
    )

    # Chassis RSP publishes base_link -> lidar_link; complete the sensor leaf frames
    # (lidar_link -> imu_link -> livox_frame) without touching chassis TF authority.
    tf_lidar_imu = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="n01_fast_lio_tf_lidar_imu",
        output="screen",
        arguments=["--x", "0", "--y", "0", "--z", "0",
                   "--roll", repr(lidar_imu_roll),
                   "--pitch", repr(lidar_imu_pitch),
                   "--yaw", repr(lidar_imu_yaw),
                   "--frame-id", "lidar_link", "--child-frame-id", "imu_link"],
    )
    tf_imu_livox = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="n01_fast_lio_tf_imu_livox",
        output="screen",
        arguments=["--x", "0", "--y", "0", "--z", "0",
                   "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                   "--frame-id", "imu_link", "--child-frame-id", "livox_frame"],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="n01_fast_lio_rviz",
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", rviz_config],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="Use ROS clock for isolated rosbag replay."),
        DeclareLaunchArgument(
            "map_file_path",
            default_value="/home/demo/lyy/n01_runtime/slam/fast_lio_map.pcd",
            description="Absolute output path used by /n01/fast_lio/map_save."),
        DeclareLaunchArgument(
            "map_frame_id", default_value="n01_fast_lio_map",
            description="FastLIO map frame; use map for independent N-01 localization."),
        DeclareLaunchArgument(
            "rviz", default_value="false",
            description="Start the optional FAST-LIO private-frame RViz view."),
        DeclareLaunchArgument("publish_map", default_value="true"),
        DeclareLaunchArgument("pcd_save_en", default_value="true"),
        DeclareLaunchArgument("publish_path", default_value="true"),
        DeclareLaunchArgument("filter_size_surf", default_value="0.12"),
        LogInfo(msg=[
            "[N-01 FAST-LIO2] Mapping/odometry backend only. ",
            "Reads /livox/lidar PointCloud2 + /livox/imu. ",
            "Outputs are isolated under /n01/fast_lio; TF broadcast is OFF. ",
            "Vendor SLAM topics, launch files and TF authorities are untouched. ",
            "This launch does not provide saved-map localization/relocalization."
        ]),
        OpaqueFunction(function=_prepare_map_output),
        tf_lidar_imu,
        tf_imu_livox,
        fast_lio,
        rviz,
    ])
