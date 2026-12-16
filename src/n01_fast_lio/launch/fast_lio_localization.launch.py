"""FAST-LIO2 independent mapping + saved-map localization for N-01."""
import os
import shutil

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("n01_fast_lio"), "launch", "fast_lio_mapping.launch.py"
        ])),
        launch_arguments={
            "publish_map": "false",
            "pcd_save_en": "false",
            "publish_path": "false",
            "filter_size_surf": "0.25",
            "map_frame_id": "n01_fast_lio_map",
            "rviz": LaunchConfiguration("rviz"),
            "map_file_path": LaunchConfiguration("map_file_path"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    core_cpu = os.environ.get('N01_LOC_CORE_CPU_SET') or ('0-1' if (os.cpu_count() or 1) >= 8 else '')
    # Humble concatenates prefix substitutions before splitting the command.
    prefix = ['taskset -c ', core_cpu] if core_cpu and shutil.which('taskset') else None
    threads = '1' if len(set(core_cpu.replace('-', ',').split(','))) == 1 else '2'
    core_env = {'OMP_NUM_THREADS': threads} if prefix else {}
    cpp_relocalizer = Node(
        prefix=prefix, additional_env=core_env,
        package="n01_fast_lio_loc",
        executable="n01_fast_lio_loc_node",
        name="n01_fast_lio_relocalizer",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_cpp_relocalizer")),
        parameters=[{
            "map_file_path": LaunchConfiguration("saved_map_path"),
            "map_frame": "map",
            "fastlio_map_frame": "n01_fast_lio_map",
            "base_frame": "base_link",
            "imu_frame": "imu_link",
            "cloud_topic": "/n01/fast_lio/cloud_registered_body",
            "odom_topic": "/n01/fast_lio/odometry",
            "wheel_odom_topic": "/odom",
            "initialpose_topic": "/initialpose",
            "alignment_topic": "/n01/fast_lio/map_alignment",
            "status_topic": "/n01/fast_lio/relocalization_status",
            "reference_map_topic": "/n01/fast_lio/reference_map",
            "icp_period_s": 0.2,
            "auto_relocalize": True,
            "last_known_pose_path": "/home/demo/lyy/n01_runtime/last_known_pose.json",
            "global_search_period_s": 2.0,
            "wheel_aid_enabled": True,
        }],
    )
    relocalizer = Node(
        prefix=prefix, additional_env=core_env,
        package="n01_fast_lio",
        executable="n01_fast_lio_relocalizer",
        name="n01_fast_lio_relocalizer",
        output="screen",
        condition=UnlessCondition(LaunchConfiguration("use_cpp_relocalizer")),
        parameters=[{
            "map_file_path": LaunchConfiguration("saved_map_path"),
            "map_frame": "map",
            "fastlio_map_frame": "n01_fast_lio_map",
            "base_frame": "base_link",
            "imu_frame": "imu_link",
            "cloud_topic": "/n01/fast_lio/cloud_registered_body",
            "odom_topic": "/n01/fast_lio/odometry",
            "initialpose_topic": "/initialpose",
            "alignment_topic": "/n01/fast_lio/map_alignment",
        }],
    )
    adapter = Node(
        package="n01_fast_lio",
        executable="n01_fast_lio_pose_adapter",
        name="n01_fast_lio_pose_adapter",
        output="screen",
        parameters=[{
            "input_topic": "/n01/fast_lio/odometry",
            "pose_topic": "/robot_pose",
            "status_topic": "/loc_status",
            "map_frame": "map",
            "fastlio_map_frame": "n01_fast_lio_map",
            "base_frame": "base_link",
            "imu_frame": "imu_link",
            "alignment_topic": "/n01/fast_lio/map_alignment",
            "relocalization_status_topic": "/n01/fast_lio/relocalization_status",
            "operation_mode": "localization",
            "require_alignment": True,
            "publish_tf": True,
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "map_file_path",
            default_value="/home/demo/lyy/n01_runtime/slam/fast_lio_map.pcd"),
        DeclareLaunchArgument(
            "saved_map_path",
            default_value="/home/demo/lyy/slam_data/maps/mapping_lite_20261109_140536_087.pcd"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_cpp_relocalizer", default_value="true"),
        LogInfo(msg=(
            "[N-01 FAST-LIO2] independent mapping+localization: saved PCD ICP "
            "requires /initialpose; only after ICP success publish /robot_pose, "
            "/loc_status=tracking and map->base_link TF.")),
        mapping,
        cpp_relocalizer,
        relocalizer,
        adapter,
    ])
