"""Simulation-ready navigation stack launcher for Hive2 (MuJoCo / Gazebo / Isaac Sim).

Wraps live_scan.launch.py with use_sim_time:=true and sensible simulation defaults.
Requires the simulation environment to provide:
  - /clock (when use_sim_time:=true)
  - /odom (nav_msgs/Odometry, odom -> base_link)
  - /joint_states (sensor_msgs/JointState, wheel/steer + leg joints)
  - /robot_description (std_msgs/String, Hive2 URDF)
  - /n01/localization/pose (nav_msgs/Odometry, map -> base_link; truth or SLAM)
  - /n01/localization/status (diagnostic_msgs/DiagnosticArray, tracking_ready)
  - /cloud_registered_body (sensor_msgs/PointCloud2 in imu_link) or direct /cloud in map
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("n01_live_navigation")
    live_scan_launch = os.path.join(pkg_share, "launch", "live_scan.launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("map_mode", default_value="realtime", choices=["realtime", "offline"]),
        DeclareLaunchArgument("pcd_path", default_value=""),
        DeclareLaunchArgument("pcd_map_frame_asserted", default_value="false"),
        DeclareLaunchArgument("navigation_speed_mps", default_value="0.4"),
        DeclareLaunchArgument("ground_z_map_m", default_value="0.0"),
        DeclareLaunchArgument("ground_slope_x", default_value="0.0"),
        DeclareLaunchArgument("ground_slope_y", default_value="0.0"),
        DeclareLaunchArgument("start_scan_bridge", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("map_id", default_value="sim_map"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(live_scan_launch),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "map_mode": LaunchConfiguration("map_mode"),
                "pcd_path": LaunchConfiguration("pcd_path"),
                "pcd_map_frame_asserted": LaunchConfiguration("pcd_map_frame_asserted"),
                "navigation_speed_mps": LaunchConfiguration("navigation_speed_mps"),
                "ground_z_map_m": LaunchConfiguration("ground_z_map_m"),
                "ground_slope_x": LaunchConfiguration("ground_slope_x"),
                "ground_slope_y": LaunchConfiguration("ground_slope_y"),
                "start_scan_bridge": LaunchConfiguration("start_scan_bridge"),
                "rviz": LaunchConfiguration("rviz"),
                "map_id": LaunchConfiguration("map_id"),
            }.items(),
        ),
    ])
