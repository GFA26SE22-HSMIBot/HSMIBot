"""KEEP_OUT checks using synced zone polygons from the configuration cache."""

from __future__ import annotations

from typing import Iterable, Sequence, Tuple

from robot_agent.world_model.models import WorldPoint, ZoneModel
PathPoint = Tuple[float, float]


def keep_out_zones(zones: Iterable[ZoneModel]) -> Tuple[ZoneModel, ...]:
    return tuple(zone for zone in zones if zone.zone_type == "KEEP_OUT")


def point_in_keep_out(x: float, y: float, zones: Iterable[ZoneModel]) -> bool:
    point = (x, y)
    for zone in keep_out_zones(zones):
        if point_in_polygon(point, zone.boundary):
            return True
    return False


def _segment_intersects(a: PathPoint, b: PathPoint, c: WorldPoint, d: WorldPoint) -> bool:
  def orient(p, q, r):
    return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

  def on_segment(p, q, r):
    return (
        min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
        and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9
    )

  p, q, r, s = a, b, (c.x, c.y), (d.x, d.y)
  o1, o2, o3, o4 = orient(p, q, r), orient(p, q, s), orient(r, s, p), orient(r, s, q)
  if o1 == 0 and on_segment(p, r, q):
    return True
  if o2 == 0 and on_segment(p, s, q):
    return True
  if o3 == 0 and on_segment(r, p, s):
    return True
  if o4 == 0 and on_segment(r, q, s):
    return True
  return (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0)


def segment_crosses_polygon(a: PathPoint, b: PathPoint, polygon: Sequence[WorldPoint]) -> bool:
    if len(polygon) < 3:
        return False
    for index, start in enumerate(polygon):
        end = polygon[(index + 1) % len(polygon)]
        if _segment_intersects(a, b, start, end):
            return True
    mid = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
    return point_in_polygon(mid, polygon)


def point_in_polygon(point: PathPoint, polygon: Sequence[WorldPoint]) -> bool:
    x, y = point
    inside = False
    for index, start in enumerate(polygon):
        end = polygon[(index + 1) % len(polygon)]
        if ((start.y > y) != (end.y > y)):
            cross_x = start.x + (y - start.y) * (end.x - start.x) / (end.y - start.y)
            if x < cross_x:
                inside = not inside
    return inside


def path_crosses_keep_out(path: Sequence[PathPoint], zones: Iterable[ZoneModel]) -> bool:
    keep = keep_out_zones(zones)
    if not path or not keep:
        return False
    for zone in keep:
        for point in path:
            if point_in_polygon(point, zone.boundary):
                return True
        for index in range(len(path) - 1):
            if segment_crosses_polygon(path[index], path[index + 1], zone.boundary):
                return True
    return False