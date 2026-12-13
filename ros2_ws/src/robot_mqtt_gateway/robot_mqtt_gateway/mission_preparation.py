"""Stationary, bounded localization before the first Robot step of a Mission."""

import math

from robot_mqtt_gateway.protocol import Rejected


PREPARATION_SECONDS = 30
ATTEMPT_SECONDS = 14
MATCH_ERRORS = {
    'AUTO_LOCALIZE_AMBIGUOUS': 'LOCALIZATION_AMBIGUOUS',
    'AUTO_LOCALIZE_NO_MATCH': 'LOCALIZATION_UNCERTAIN',
    'AUTO_LOCALIZE_TIMEOUT': 'LOCALIZATION_TIMEOUT',
    'NOT_READY': 'NAVIGATION_NOT_READY',
}
RETRYABLE = {'LOCALIZATION_AMBIGUOUS', 'LOCALIZATION_UNCERTAIN', 'LOCALIZATION_TIMEOUT',
             'LOCALIZATION_SENSOR_UNAVAILABLE', 'NAVIGATION_NOT_READY'}


def poses_agree(first, second, distance, angle):
    yaw_error = abs(math.remainder(first[2] - second[2], 2 * math.pi))
    return math.hypot(first[0] - second[0], first[1] - second[1]) <= distance and yaw_error <= angle


class MissionPreparation:
    def __init__(self, mission_id, command_id, identity, ros, worker, now):
        self.mission_id, self.command_id, self.identity = mission_id, command_id, identity
        self.ros, self.worker = ros, worker
        self.deadline = now + PREPARATION_SECONDS
        self.next_check = now
        self.attempts = 0
        self.work = self.seeded_at = self.sample = None
        self.local = self.since = self.match = self.pose = None
        self.ros.localization.preparing_mission = mission_id
        self.ros.localization.reset()

    def poll(self, now):
        if now >= self.deadline:
            raise Rejected('LOCALIZATION_TIMEOUT')
        if now < self.next_check:
            return False
        self.next_check = now + 0.2
        try:
            return self._poll_attempt(now)
        except Rejected as exc:
            code = MATCH_ERRORS.get(exc.args[0], exc.args[0])
            if code not in RETRYABLE or self.attempts >= 2:
                raise Rejected(code) from None
            self.work = self.seeded_at = self.sample = None
            self.next_check = now + 0.5
            self.ros.nomotion_remaining = 0
            self.ros.localization.reset()
            return False

    def _poll_attempt(self, now):
        if self.work is None:
            self.attempts += 1
            self.attempt_deadline = now + ATTEMPT_SECONDS
            self.local, scan, self.since = self.ros.prepare_mission_scan(self.identity)
            self.work = self.worker.submit(self.ros._match_pose, self.local, scan)
            return False
        if not self.work.done():
            return False  # matching has its own CPU deadline, and never touches ROS
        if now >= self.attempt_deadline:
            raise Rejected('LOCALIZATION_UNCERTAIN')
        current = self.ros.check_mission_map(self.identity)
        if current.record != self.local.record:
            raise Rejected('LOCALIZATION_MAP_MISMATCH')
        if self.ros.localization.stationary_through(self.since) is None:
            raise Rejected('LOCALIZATION_SENSOR_UNAVAILABLE')
        if self.seeded_at is None:
            self.match = self.work.result()[:3]
            stamp = self.ros._publish_initial_pose(*self.match)
            self.seeded_at = stamp.sec + stamp.nanosec / 1e9
            self.next_nomotion = now + 2.5
            return False
        sample = self.ros.mission_pose_sample(self.seeded_at)
        if now >= self.next_nomotion:
            self.ros._request_nomotion()
            self.next_nomotion = now + 2.5
        if sample is None:
            return False
        sampled_at, pose = sample
        if not poses_agree(self.match, pose, 0.30, math.radians(20)):
            self.sample = None
            return False
        if self.sample is None or not poses_agree(self.sample[1], pose, 0.12, math.radians(8)):
            self.sample = sample
            return False
        if sampled_at - self.sample[0] < 0.25 or not self.ros.confirm_mission_pose(current, pose):
            return False
        self.pose = pose
        return True

    def close(self):
        self.ros.localization.preparing_mission = None
        self.ros.nomotion_remaining = 0
        if self.work is not None:
            self.work.cancel()
        if self.pose is None:
            self.ros.localization.reset()
