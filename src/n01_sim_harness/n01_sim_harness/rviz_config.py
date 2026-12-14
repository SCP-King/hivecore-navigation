"""Build the RViz configuration for recorded simulation scenes."""
from pathlib import Path

import yaml

WINDOW_WIDTH, WINDOW_HEIGHT = 1280, 720
_RVIZ_FRAME_RATE = 25


def _topic(path, *, transient=False, best_effort=False):
    return {
        "Value": path, "Depth": 5, "History Policy": "Keep Last",
        "Reliability Policy": "Best Effort" if best_effort else "Reliable",
        "Durability Policy": "Transient Local" if transient else "Volatile",
    }


def _robot_model(name, topic, prefix=""):
    return {
        "Class": "rviz_default_plugins/RobotModel", "Name": name, "Enabled": True,
        "Description Source": "Topic", "Description Topic": _topic(topic, transient=True),
        "TF Prefix": prefix, "Visual Enabled": True, "Collision Enabled": False,
    }


def _display(kind, name, path, *, transient=False, best_effort=False, **properties):
    return {"Class": f"rviz_default_plugins/{kind}", "Name": name, "Enabled": True,
            "Topic": _topic(path, transient=transient, best_effort=best_effort), **properties}


def generate_rviz_config(
    r3_names: list[str], out_path: Path, *,
    width: int = WINDOW_WIDTH, height: int = WINDOW_HEIGHT, x: int = 0, y: int = 32,
) -> Path:
    displays = [_robot_model("R2 Ego", "/robot_description")]
    displays.extend(_robot_model(name, f"/{name}/robot_description", name) for name in r3_names)
    displays.extend([
        _display("MarkerArray", "Factory", "/sim/factory_3d", transient=True),
        _display("Map", "Live planning map", "/sim/planning_grid_floor", transient=True,
                 Alpha=0.35, **{"Color Scheme": "costmap", "Draw Behind": False}),
        _display("MarkerArray", "Humans", "/sim/humans_3d"),
        _display("MarkerArray", "Pallets and robot badges", "/sim/pallets_3d"),
        _display("MarkerArray", "Dynamic tracks", "/n01/live_navigation/dynamic_obstacle_tracks"),
        _display("MarkerArray", "LiDAR range", "/sim/lidar_fov_3d"),
        _display("PointCloud2", "Lidar returns", "/cloud", best_effort=True, Alpha=0.75,
                 Style="Points", **{"Color Transformer": "FlatColor", "Color": "168; 229; 244",
                                    "Size (Pixels)": 3}),
        _display("Path", "Global path", "/planning/global_path", transient=True, Color="55; 206; 255"),
        _display("Path", "Navigation path", "/n01/navigation/path", transient=True, Color="81; 242; 120"),
    ])
    config = {
        "Panels": [],
        "Visualization Manager": {
            "Class": "", "Displays": displays, "Enabled": True,
            "Global Options": {
                "Fixed Frame": "map", "Background Color": "31; 37; 46", "Frame Rate": _RVIZ_FRAME_RATE,
            },
            "Views": {"Current": {
                "Class": "rviz_default_plugins/ThirdPersonFollower", "Name": "Factory chase",
                "Target Frame": "base_link", "Distance": 15.5, "Pitch": 0.58, "Yaw": 2.65,
                "Focal Point": {"X": 1.8, "Y": 0.0, "Z": 0.4},
            }},
        },
        "Window Geometry": {"Width": width, "Height": height, "X": x, "Y": y},
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return out_path
