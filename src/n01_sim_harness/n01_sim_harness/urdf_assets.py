"""Load standalone CAD descriptions for the simulation's TF trees."""
from functools import lru_cache
import os
from pathlib import Path
import subprocess
from urllib.parse import unquote, urlsplit
from xml.etree import ElementTree as ET

from .mesh_lod import decimate_stl_cached

R2_PREFIX = Path("/opt/hivecore/hive2-motion/07ee3d0/install")
R2_PACKAGE = R2_PREFIX / "share/hive2_description"
SIM_ASSETS = Path("/home/demo/lyy/r2_scan_sim_FULL_20261130/r2_scan_sim_FULL")
R3_PACKAGE = SIM_ASSETS / "deps/r3_description"

_WHEELS = frozenset(("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"))
_TRANSPORT_ARM = dict(zip(
    (f"arm_joint_{index}" for index in range(1, 8)),
    (0.0, -1.35, 0.0, 2.0, 0.0, -0.65, 0.0),
))


def _resolve_meshes(robot: ET.Element, package: Path, use_lod: bool) -> str:
    package_prefix = f"package://{package.name}/"
    resolved = {}
    for mesh in robot.iter("mesh"):
        filename = mesh.attrib["filename"]
        if filename not in resolved:
            uri = urlsplit(filename)
            if filename.startswith(package_prefix):
                source = package / unquote(filename[len(package_prefix):])
            elif uri.scheme == "file" and not uri.netloc:
                source = Path(unquote(uri.path))
            else:
                raise ValueError(f"unresolved URDF mesh: {filename}")
            if not source.is_file() or source.suffix.lower() != ".stl":
                raise ValueError(f"missing or invalid STL: {source}")
            if use_lod:
                name = source.stem.lower()
                limit = 800 if any(part in name for part in ("leg", "wheel", "ankle")) else 2000
                if package == R2_PACKAGE and name != "base_link":
                    limit = 250
                source = decimate_stl_cached(source, max_triangles=limit)
            resolved[filename] = source.as_uri()
        mesh.set("filename", resolved[filename])
    return ET.tostring(robot, encoding="unicode")


@lru_cache(maxsize=2)
def load_r2_urdf(use_lod: bool = True) -> str:
    env = os.environ.copy()
    for variable in ("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH"):
        env[variable] = os.pathsep.join(filter(None, (str(R2_PREFIX), env.get(variable))))
    try:
        expanded = subprocess.run(
            ["xacro", str(R2_PACKAGE / "urdf/hive2.urdf.xacro")],
            env=env, check=True, capture_output=True, text=True, timeout=20,
        )
    except (OSError, subprocess.SubprocessError):
        fallback = SIM_ASSETS / "integration/urdf/r2_slam.urdf"
        robot = ET.fromstring(fallback.read_text(encoding="utf-8"))
    else:
        robot = ET.fromstring(expanded.stdout)

    # The simulator owns the live base_link and lidar_link transforms.
    for joint in robot.findall("joint"):
        if joint.find("child").get("link") == "base_link" or (
            joint.find("child").get("link") == "lidar_link"
        ):
            robot.remove(joint)
    for link in robot.findall("link"):
        if link.get("name") in {"world", "base_footprint", "lidar_link"}:
            robot.remove(link)
    return _resolve_meshes(robot, R2_PACKAGE, use_lod)


@lru_cache(maxsize=2)
def load_r3_urdf(use_lod: bool = True) -> str:
    xml = (SIM_ASSETS / "integration/urdf/r3_slam.urdf").read_text(encoding="utf-8")
    return _resolve_meshes(ET.fromstring(xml), R3_PACKAGE, use_lod)


def extract_movable_joints(urdf_xml: str) -> list[str]:
    movable = {"revolute", "continuous", "prismatic"}
    return [joint.attrib["name"] for joint in ET.fromstring(urdf_xml).findall("joint")
            if joint.get("type") in movable]


def build_r3_joint_positions(
    joint_names: list[str], distance_travelled_m: float, wheel_radius_m: float = 0.11,
) -> list[float]:
    if wheel_radius_m <= 0:
        raise ValueError("wheel radius must be positive")
    spin = distance_travelled_m / wheel_radius_m
    return [spin if name in _WHEELS else _TRANSPORT_ARM.get(name, 0.0)
            for name in joint_names]
