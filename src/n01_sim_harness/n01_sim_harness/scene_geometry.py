"""Transport-independent geometry primitives for the 3D scene."""
from dataclasses import dataclass
import math

XYZ = tuple[float, float, float]
Color = tuple[float, float, float, float]
Quaternion = tuple[float, float, float, float]


def orientation(yaw: float, pitch: float = 0.0) -> Quaternion:
    """Compose a local Y pitch with a world Z heading."""
    s, c = math.sin(yaw / 2), math.cos(yaw / 2)
    p, q = math.sin(pitch / 2), math.cos(pitch / 2)
    return -s * p, c * p, s * q, c * q


@dataclass(frozen=True)
class Shape:
    name: str
    kind: str
    position: XYZ
    scale: XYZ
    color: Color
    rotation: Quaternion = (0.0, 0.0, 0.0, 1.0)
    text: str = ""
    points: tuple[XYZ, ...] = ()


@dataclass(frozen=True)
class Placement:
    x: float
    y: float
    z: float
    yaw: float

    def point(self, local: XYZ) -> XYZ:
        x, y, z = local
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y, self.z + z

    def shape(self, name, kind, center, scale, color, pitch=0.0):
        return Shape(name, kind, self.point(center), scale, color, orientation(self.yaw, pitch))


def label(name: str, text: str, position: XYZ, height: float, *,
          color: Color = (1.0, 0.98, 0.86, 1.0)) -> Shape:
    return Shape(name, "text", position, (0.0, 0.0, height), color, text=text)
