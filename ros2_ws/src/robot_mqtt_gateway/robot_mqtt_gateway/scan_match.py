"""AUTO_LOCALIZE: where on the registered map does the current LiDAR scan fit? ROS-free, numpy only.

A brute-force correlative search over every free cell and heading, then a local refinement of the
best distinct candidates. The answer only seeds AMCL (/initialpose): it never grants motion, never
confirms localization and never writes START. A scan that fits nowhere, or that fits two distinct
places almost equally well (symmetric rooms), is refused instead of guessed.
"""

import math
import time

import numpy as np

COARSE_STEP_M = 0.10
COARSE_YAW_STEPS = 120  # 3 degrees
REFINE_ROUNDS = ((0.05, math.radians(2.0)), (0.025, math.radians(1.0)), (0.0125, math.radians(0.5)))
REFINE_CANDIDATES = 8
SIGMA_COARSE_M = 0.15
SIGMA_FINE_M = 0.05
CLEARANCE_M = 0.10  # the robot center cannot be inside or touching a wall
MIN_BEAM_M = 0.20  # closer returns are the robot's own body
MAX_BEAM_M = 8.0
COARSE_BEAMS = 180
FINE_BEAMS = 360
MIN_BEAMS = 60
MIN_SCORE = 0.45
MAX_SECOND_RATIO = 0.90
DISTINCT_M = 0.50
DISTINCT_YAW = math.radians(30.0)
DISTANCE_CAP_M = 1.0
TIME_BUDGET_S = 6.0


class NoMatch(Exception):
    """The scan does not fit the map well enough anywhere."""


class Ambiguous(Exception):
    """Two distinct poses fit about equally well."""


class MapField:
    """Likelihood fields of one trinary map (origin yaw 0), built once and reused for every request."""

    def __init__(self, raster, params):
        width, height, maximum, pixels = raster
        if float(params['origin'][2]) != 0.0:
            raise ValueError('rotated map origin is not supported')
        image = np.asarray(bytearray(pixels) if isinstance(pixels, (bytes, bytearray)) else pixels,
                           dtype=np.float64).reshape(height, width)[::-1]  # row 0 = lowest y
        shade = image / float(maximum)
        occupancy = shade if params['negate'] else 1.0 - shade
        occupied = occupancy > params['occupied_thresh']
        free = occupancy < params['free_thresh']
        if not occupied.any():
            raise ValueError('map has no occupied cells')
        self.resolution = float(params['resolution'])
        self.origin = (float(params['origin'][0]), float(params['origin'][1]))
        self.width, self.height = width, height
        distance = _distance(occupied, self.resolution)
        # Every endpoint (beam < MAX_BEAM_M plus a laser mount well under 1 m) stays inside the zero border.
        self.pad = int(math.ceil((MAX_BEAM_M + 1.0) / self.resolution)) + 2
        self.coarse = self._padded(np.exp(-distance ** 2 / (2 * SIGMA_COARSE_M ** 2)), ~free & ~occupied)
        self.fine = self._padded(np.exp(-distance ** 2 / (2 * SIGMA_FINE_M ** 2)), ~free & ~occupied)
        step = max(1, int(round(COARSE_STEP_M / self.resolution)))
        rows, cols = np.nonzero(free & (distance >= CLEARANCE_M))
        keep = (rows % step == 0) & (cols % step == 0)
        self.cells = np.stack([rows[keep], cols[keep]], axis=1)
        if not len(self.cells):
            raise ValueError('map has no free cells')

    def _padded(self, field, unknown):
        field = np.where(unknown, 0.0, field)  # an endpoint in unexplored space is no evidence
        return np.pad(field, self.pad).ravel().astype(np.float32)

    def coarse_scores(self, yaw, points, cells):
        """score() for candidates at cell centers: the endpoint offsets are whole cells, so integer adds suffice."""
        c, s = math.cos(yaw), math.sin(yaw)
        dcol = np.floor(0.5 + (points[:, 0] * c - points[:, 1] * s) / self.resolution).astype(np.int64)
        drow = np.floor(0.5 + (points[:, 0] * s + points[:, 1] * c) / self.resolution).astype(np.int64)
        stride = self.width + 2 * self.pad
        base = (cells[:, 0] + self.pad) * stride + cells[:, 1] + self.pad
        return self.coarse[base[:, None] + (drow * stride + dcol)[None, :]].mean(axis=1)

    def score(self, field, xs, ys, yaw, points):
        """Mean likelihood of the scan endpoints for base poses (xs[i], ys[i], yaw)."""
        c, s = math.cos(yaw), math.sin(yaw)
        px = points[:, 0] * c - points[:, 1] * s
        py = points[:, 0] * s + points[:, 1] * c
        col = np.floor((xs[:, None] + px[None, :] - self.origin[0]) / self.resolution).astype(np.int64)
        row = np.floor((ys[:, None] + py[None, :] - self.origin[1]) / self.resolution).astype(np.int64)
        limit = self.pad - 1
        col = np.clip(col, -limit, self.width + limit - 1) + self.pad
        row = np.clip(row, -limit, self.height + limit - 1) + self.pad
        return field[row * (self.width + 2 * self.pad) + col].mean(axis=1)


def _distance(occupied, resolution):
    """Chamfer distance (m) to the nearest occupied cell, capped at DISTANCE_CAP_M."""
    cap = DISTANCE_CAP_M / resolution
    distance = np.where(occupied, 0.0, cap)
    steps = ((0, 1, 1.0), (1, 0, 1.0), (0, -1, 1.0), (-1, 0, 1.0),
             (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)))
    for _ in range(int(math.ceil(cap)) + 1):
        padded = np.pad(distance, 1, constant_values=cap)
        updated = distance
        for dr, dc, weight in steps:
            shifted = padded[1 + dr:1 + dr + distance.shape[0], 1 + dc:1 + dc + distance.shape[1]]
            updated = np.minimum(updated, shifted + weight)
        if np.array_equal(updated, distance):
            break
        distance = updated
    return np.minimum(distance, cap) * resolution


def scan_points(ranges, angle_min, angle_increment, range_min, range_max, rotation, translation):
    """Valid scan endpoints in the base frame; rotation is the 2x2 x/y block of base<-laser."""
    ranges = np.asarray(ranges, dtype=np.float64)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    low, high = max(float(range_min), MIN_BEAM_M), min(float(range_max), MAX_BEAM_M)
    valid = np.isfinite(ranges) & (ranges > low) & (ranges < high)
    laser = np.stack([ranges[valid] * np.cos(angles[valid]), ranges[valid] * np.sin(angles[valid])], axis=1)
    return laser @ np.asarray(rotation, dtype=np.float64).T + np.asarray(translation, dtype=np.float64)


def _subsample(points, count):
    if len(points) <= count:
        return points
    return points[np.linspace(0, len(points) - 1, count).astype(np.int64)]


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _distinct(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]) > DISTINCT_M or abs(_wrap(a[2] - b[2])) > DISTINCT_YAW


def localize(field, points, clock=time.monotonic):
    """(x, y, yaw, score, second) of the base in the map; NoMatch, Ambiguous or TimeoutError otherwise."""
    if len(points) < MIN_BEAMS:
        raise NoMatch('too few valid beams')
    started = clock()
    coarse_points = _subsample(points, COARSE_BEAMS)
    fine_points = _subsample(points, FINE_BEAMS)
    xs = field.origin[0] + (field.cells[:, 1] + 0.5) * field.resolution
    ys = field.origin[1] + (field.cells[:, 0] + 0.5) * field.resolution
    chunk = max(1, 2_000_000 // len(coarse_points))
    found = []
    for k in range(COARSE_YAW_STEPS):
        yaw = _wrap(2 * math.pi * k / COARSE_YAW_STEPS)
        for start in range(0, len(xs), chunk):
            scores = field.coarse_scores(yaw, coarse_points, field.cells[start:start + chunk])
            best = np.argsort(scores)[-REFINE_CANDIDATES:]
            found.extend((float(scores[i]), float(xs[start + i]), float(ys[start + i]), yaw) for i in best)
        if clock() - started > TIME_BUDGET_S:
            raise TimeoutError('AUTO_LOCALIZE_TIMEOUT')
    found.sort(reverse=True)
    seeds = []
    for score, x, y, yaw in found:
        if all(_distinct((x, y, yaw), seed) for seed in seeds):
            seeds.append((x, y, yaw))
        if len(seeds) == REFINE_CANDIDATES:
            break
    refined = sorted((_refine(field, seed, fine_points) for seed in seeds), reverse=True)
    if clock() - started > TIME_BUDGET_S:
        raise TimeoutError('AUTO_LOCALIZE_TIMEOUT')
    best_score, best = refined[0][0], refined[0][1:]
    second = max((score for score, *pose in refined[1:] if _distinct(best, pose)), default=0.0)
    if best_score < MIN_SCORE:
        raise NoMatch('best score %.3f' % best_score)
    if second > MAX_SECOND_RATIO * best_score:
        raise Ambiguous('best %.3f second %.3f' % (best_score, second))
    return best[0], best[1], best[2], best_score, second


def _refine(field, seed, points):
    x, y, yaw = seed
    best = None
    for step, yaw_step in REFINE_ROUNDS:
        offsets = np.arange(-2, 3) * step
        gx, gy = np.meshgrid(x + offsets, y + offsets)
        gx, gy = gx.ravel(), gy.ravel()
        for dyaw in np.arange(-2, 3) * yaw_step:
            candidate = _wrap(yaw + dyaw)
            scores = field.score(field.fine, gx, gy, candidate, points)
            i = int(np.argmax(scores))
            if best is None or scores[i] > best[0]:
                best = (float(scores[i]), float(gx[i]), float(gy[i]), candidate)
        x, y, yaw = best[1:]
    return best
