"""Build the factory's static geometry from the map builder's scene manifest."""
import math

from .scene_geometry import Shape, label, orientation

CONCRETE = (0.48, 0.50, 0.53, 1.0)
WALL = (0.65, 0.69, 0.73, 1.0)
BLUE = (0.08, 0.30, 0.62, 1.0)
ORANGE = (0.84, 0.39, 0.12, 1.0)
DECK = (0.32, 0.34, 0.36, 1.0)
CARTONS = ((0.66, 0.48, 0.29, 1.0), (0.79, 0.64, 0.41, 1.0))
YELLOW = (0.95, 0.78, 0.13, 1.0)
CHARCOAL = (0.17, 0.19, 0.21, 1.0)


def _color(hex_color, default):
    if not hex_color:
        return default
    rgb = bytes.fromhex(hex_color.removeprefix("#"))
    r, g, b = rgb
    return r / 255, g / 255, b / 255, 1.0


def _box(name, bounds, bottom, height, color):
    x0, y0, x1, y1 = bounds
    return Shape(name, "cube", ((x0 + x1) / 2, (y0 + y1) / 2, bottom + height / 2),
                 (x1 - x0, y1 - y0, height), color)


def _rack(entry, floor):
    x0, y0, x1, y1 = entry["bounds_xy"]
    height = entry["height_m"]
    tiers = max(1, int(entry.get("tiers", 3)))
    bays = math.ceil((x1 - x0) / 2.6)
    span = (x1 - x0) / bays
    thickness = min(0.08, (y1 - y0) / 5, span / 5)
    beam_height = min(0.11, height / (5 * tiers))
    paint = _color(entry.get("color"), ORANGE)
    for bay in range(bays + 1):
        x = min(x0 + bay * span, x1 - thickness)
        for y in (y0, y1 - thickness):
            yield _box("upright", (x, y, x + thickness, y + thickness), floor, height, BLUE)
    for bay in range(bays):
        left = x0 + bay * span + thickness
        right = x0 + (bay + 1) * span - thickness
        for tier in range(tiers):
            bottom = floor + height * (tier + 0.28) / tiers
            for y in (y0, y1 - thickness):
                yield _box("beam", (left, y, right, y + thickness), bottom, beam_height, paint)
            yield _box("deck", (left, y0 + thickness, right, y1 - thickness),
                       bottom, beam_height, DECK)
            for slot in range(2):
                if (bay + 2 * tier + slot) % 5 != 0:
                    x = left + (right - left) * (0.08 + 0.46 * slot)
                    top = min(0.68, 0.60 * height / tiers) * (1 - slot * 0.23)
                    depth = y1 - y0
                    yield _box("carton", (x, y0 + depth * 0.12,
                                          x + (right - left) * 0.38, y1 - depth * 0.14),
                               bottom + beam_height, top, CARTONS[slot])


def _pillar(entry, floor):
    bounds, height = entry["bounds_xy"], entry["height_m"]
    yield _box("pillar", bounds, floor, height, CONCRETE)
    guard = min(height, 0.9)
    x0, y0, x1, y1 = bounds
    jacket = (x0 - 0.007, y0 - 0.007, x1 + 0.007, y1 + 0.007)
    for band in range(5):
        yield _box("safety_band", jacket, floor + band * guard / 5, guard / 5,
                   YELLOW if band % 2 == 0 else CHARCOAL)


def _lane(entry, floor):
    paint = _color(entry.get("color"), YELLOW)
    width = entry.get("width_m", 0.10)
    for (x0, y0), (x1, y1) in zip(entry["points"], entry["points"][1:]):
        dx, dy = x1 - x0, y1 - y0
        length = math.hypot(dx, dy)
        if length > 0:
            yield Shape("lane", "cube", ((x0 + x1) / 2, (y0 + y1) / 2, floor + 0.008),
                        (length + width, width, 0.012), paint, orientation(math.atan2(dy, dx)))


def build_factory_markers(scene: dict) -> list[Shape]:
    floor = scene["floor_z"]
    shapes = [_box("slab", scene["bounds_xy"], floor - 0.22, 0.22, CONCRETE)]
    for group, color in (("walls", WALL), ("boxes", CARTONS[0])):
        shapes.extend(_box(group, entry["bounds_xy"], floor, entry["height_m"], color)
                      for entry in scene.get(group, []))
    for entry in scene.get("curved_walls", []):
        x0, y0 = entry["p0"]
        x1, y1 = entry["p1"]
        dx, dy = x1 - x0, y1 - y0
        height = entry["height_m"]
        shapes.append(Shape("curved_wall", "cube",
                            ((x0 + x1) / 2, (y0 + y1) / 2, floor + height / 2),
                            (math.hypot(dx, dy), entry["thickness_m"], height),
                            WALL, orientation(math.atan2(dy, dx))))
    for group, builder in (("racks", _rack), ("pillars", _pillar), ("lanes", _lane)):
        for entry in scene.get(group, []):
            shapes.extend(builder(entry, floor))
    for zone in scene.get("zones", []):
        shapes.append(label("zone", zone["name"],
                            (zone["x"], zone["y"], floor + zone.get("height_m", 2.9)), 0.43))
    return shapes
