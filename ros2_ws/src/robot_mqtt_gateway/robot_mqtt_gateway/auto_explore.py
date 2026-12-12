"""Frontier-based auto-mapping velocity commands (pure helpers; no ROS import).

Used only while Mapping Studio driveMode is AUTO. Motion still goes through the
existing Teleop → /full/cmd_vel_nav → smoother → collision_monitor → motor bridge path.
"""

from __future__ import annotations

import math
from array import array

# OccupancyGrid cell values (signed bytes in Grid.data).
UNKNOWN = -1
FREE_MAX = 25  # map_saver free band; occupied is >= 65

# Command ceilings stay below the Gateway Teleop hard limits.
# Keep AUTO slower than MANUAL Teleop: mapping has no Nav2 costmap, only collision polygons.
LINEAR_SPEED = 0.12
ANGULAR_SPEED = 0.40
# Soft-blend once roughly aimed. Was 0.45 (~26°): live maps keep the nearest frontier
# off-axis as the ring expands, so the robot spun forever and never drove forward.
TURN_ONLY_RAD = 1.0  # ~57°
# Crawl speed while still turning toward a frontier in the front half-plane.
ARC_LINEAR_SCALE = 0.55
# Inside the AUTO stop polygon (~0.45 m). Forward would be zeroed by collision_monitor anyway.
BLOCK_RANGE = 0.40
# Subsample only on large grids so tiny unit fixtures still find frontiers.
FRONTIER_STEP_LARGE = 2
LARGE_GRID_CELLS = 20_000


def _cell(data: bytes, width: int, index: int) -> int:
    return data[index] - 256 if data[index] > 127 else data[index]


def _world_to_grid(grid, x: float, y: float):
    """Map-frame metres → (col, row) in OccupancyGrid index space (row 0 = bottom)."""
    cos_a, sin_a = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    dx, dy = x - grid.origin_x, y - grid.origin_y
    local_x = cos_a * dx + sin_a * dy
    local_y = -sin_a * dx + cos_a * dy
    col = int(math.floor(local_x / grid.resolution))
    row = int(math.floor(local_y / grid.resolution))
    return col, row


def _grid_to_world(grid, col: float, row: float):
    local_x = (col + 0.5) * grid.resolution
    local_y = (row + 0.5) * grid.resolution
    cos_a, sin_a = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    return (grid.origin_x + cos_a * local_x - sin_a * local_y,
            grid.origin_y + sin_a * local_x + cos_a * local_y)


def _is_frontier(data: bytes, width: int, height: int, col: int, row: int) -> bool:
    """Free cell with at least one 4-neighbour UNKNOWN."""
    index = row * width + col
    if not (0 <= _cell(data, width, index) <= FREE_MAX):
        return False
    for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nc, nr = col + dc, row + dr
        if 0 <= nc < width and 0 <= nr < height and _cell(data, width, nr * width + nc) == UNKNOWN:
            return True
    return False


def nearest_frontier(grid, x: float, y: float):
    """World (x, y) of the nearest frontier cell centre, or None when coverage looks done."""
    data, width, height = grid.data, grid.width, grid.height
    if isinstance(data, array):
        data = data.tobytes()
    step = FRONTIER_STEP_LARGE if width * height >= LARGE_GRID_CELLS else 1
    best, best_d2 = None, None
    for row in range(0, height, step):
        for col in range(0, width, step):
            if not _is_frontier(data, width, height, col, row):
                continue
            wx, wy = _grid_to_world(grid, col, row)
            d2 = (wx - x) ** 2 + (wy - y) ** 2
            if best_d2 is None or d2 < best_d2:
                best, best_d2 = (wx, wy), d2
    return best


def explore_command(grid, pose, *, linear=LINEAR_SPEED, angular=ANGULAR_SPEED, turn_only=TURN_ONLY_RAD,
                    front_range=None, block_range=BLOCK_RANGE):
    """(linear.x, angular.z) toward the nearest frontier, or a slow spin when none / no pose.

    pose is (x, y, yaw) in the map frame, or None when TF is not ready yet.
    front_range is the nearest LiDAR hit in a forward cone (metres), or None when unknown.
    """
    if pose is None or grid is None:
        return 0.0, angular * 0.6
    x, y, yaw = pose
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        return 0.0, angular * 0.6
    target = nearest_frontier(grid, x, y)
    if target is None:
        return 0.0, 0.0  # no frontier left — stand still (coverage done for this slice)
    bearing = math.atan2(target[1] - y, target[0] - x) - yaw
    while bearing > math.pi:
        bearing -= 2.0 * math.pi
    while bearing < -math.pi:
        bearing += 2.0 * math.pi
    # Wall / furniture in the stop box: do not keep commanding forward (collision zeros it → stuck).
    if front_range is not None and front_range < block_range:
        return 0.0, angular if bearing >= 0.0 else -angular
    turn_sign = angular if bearing > 0 else -angular
    if abs(bearing) > turn_only:
        # Front half-plane + clear path: arc instead of pure spin so coverage expands.
        if abs(bearing) < (math.pi / 2.0):
            return linear * ARC_LINEAR_SCALE, turn_sign
        return 0.0, turn_sign
    # Soft blend: turn while creeping forward once roughly aimed.
    turn = max(-angular, min(angular, bearing * 1.5))
    return linear, turn
