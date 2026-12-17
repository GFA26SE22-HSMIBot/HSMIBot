"""Spatial speed limits from Backend-resolved SPEED zones, evaluated against the localized pose.

The robot is inside a zone while any part of its footprint (circumscribed radius plus localization
tolerance) may overlap it, and is released only once it is clearly outside (exit hysteresis), so the
limit does not flap on a boundary. Without a pose every zone applies: the most restrictive limit is the
safe default. Zones are plain polygons; the Zone entity and its rules stay in the Backend.
"""

import math

# Circumradius of the 0.30 x 0.25 m Nav2 footprint (0.195 m), rounded up.
FOOTPRINT_RADIUS = 0.20
LOCALIZATION_TOLERANCE = 0.10
EXIT_HYSTERESIS = 0.10


def _inside(point, polygon):
    x, y = point
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def _segment_distance(point, a, b):
    (px, py), (ax, ay), (bx, by) = point, a, b
    dx, dy = bx - ax, by - ay
    length = dx * dx + dy * dy
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def distance(point, polygon):
    """0 inside the polygon, otherwise the distance to its boundary (metres)."""
    if _inside(point, polygon):
        return 0.0
    return min(_segment_distance(point, a, b) for a, b in zip(polygon, polygon[1:] + polygon[:1]))


class SpeedPolicy:
    def __init__(self, zones, margin=FOOTPRINT_RADIUS + LOCALIZATION_TOLERANCE, hysteresis=EXIT_HYSTERESIS):
        self.zones = list(zones)
        self.margin, self.hysteresis = margin, hysteresis
        self.engaged = set()

    def limits(self, base_linear, base_angular, pose):
        """Effective linear and angular maxima: the command bases, or a lower engaged zone limit."""
        if pose is None or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pose):
            self.engaged = set(range(len(self.zones)))
        else:
            self.engaged = {i for i, zone in enumerate(self.zones) if distance(pose, zone['polygon'])
                            <= self.margin + (self.hysteresis if i in self.engaged else 0.0)}
        linear = min([base_linear] + [self.zones[i]['max_speed'] for i in self.engaged])
        angular = min([base_angular] + [self.zones[i]['max_angular'] for i in self.engaged])
        return linear, angular

    def limit(self, base, pose):
        """The effective maximum linear speed: base (the command's own max_speed) or a lower zone limit."""
        return self.limits(base, float('inf'), pose)[0]
