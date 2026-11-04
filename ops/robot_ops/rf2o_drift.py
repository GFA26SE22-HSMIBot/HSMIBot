"""Read-only drift observer. Importing this file never imports ROS or opens DDS."""

import argparse
import json
import math
import time


class PoseDrift:
    """Relative displacement from the first valid sample; never alters an estimator."""

    def __init__(self):
        self.first = self.last = None
        self.frame = None
        self.samples = self.rejected = 0
        self.max_translation = self.max_yaw = 0.0

    def add(self, stamp, frame, x, y, yaw):
        if (not frame or not all(math.isfinite(v) for v in (stamp, x, y, yaw))
                or stamp <= 0 or self.last is not None and stamp <= self.last[0]
                or self.frame is not None and frame != self.frame):
            self.rejected += 1
            return
        value = (stamp, x, y, yaw)
        if self.first is None:
            self.first, self.frame = value, frame
        self.last = value
        self.samples += 1
        translation, rotation = self._delta()
        self.max_translation = max(self.max_translation, translation)
        self.max_yaw = max(self.max_yaw, abs(rotation))

    def _delta(self):
        _, x0, y0, yaw0 = self.first
        _, x, y, yaw = self.last
        return math.hypot(x-x0, y-y0), math.atan2(math.sin(yaw-yaw0), math.cos(yaw-yaw0))

    def report(self):
        if self.samples < 2:
            return {"samples": self.samples, "rejected": self.rejected, "available": False}
        translation, rotation = self._delta()
        return dict(available=True, samples=self.samples, rejected=self.rejected,
                    frame=self.frame, data_span_seconds=self.last[0]-self.first[0],
                    final_translation_m=translation, final_yaw_deg=math.degrees(rotation),
                    max_translation_m=self.max_translation, max_abs_yaw_deg=math.degrees(self.max_yaw))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=600)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 0.1 <= args.duration <= 3600:
        parser.error('duration must be 0.1..3600 seconds')
    # Explicit operator invocation only. No launch, command publishers or service clients.
    # rclpy may create its standard parameter-event/discovery metadata endpoints.
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(args=[])
    node = rclpy.create_node('rf2o_drift_observer', enable_rosout=False, start_parameter_services=False)
    poses = {topic: PoseDrift() for topic in ('/odom_rf2o', '/odom', '/amcl_pose')}
    scan_stats = dict(samples=0, min_beams=None, max_beams=None, valid_rays=0, total_rays=0)

    def pose_callback(topic):
        def receive(message):
            pose = message.pose.pose
            q = pose.orientation
            norm = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
            if not math.isfinite(norm) or norm < 1e-9:
                poses[topic].rejected += 1
                return
            x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
            yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
            stamp = message.header.stamp.sec+message.header.stamp.nanosec*1e-9
            poses[topic].add(stamp, message.header.frame_id, pose.position.x, pose.position.y, yaw)
        return receive

    def receive_scan(message):
        count = len(message.ranges)
        scan_stats['samples'] += 1
        scan_stats['min_beams'] = count if scan_stats['min_beams'] is None else min(count, scan_stats['min_beams'])
        scan_stats['max_beams'] = count if scan_stats['max_beams'] is None else max(count, scan_stats['max_beams'])
        scan_stats['total_rays'] += count
        scan_stats['valid_rays'] += sum(math.isfinite(r) and r > 0 and message.range_min <= r <= message.range_max for r in message.ranges)

    subscriptions = [node.create_subscription(Odometry, topic, pose_callback(topic), qos_profile_sensor_data)
                     for topic in ('/odom_rf2o', '/odom')]
    subscriptions.append(node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', pose_callback('/amcl_pose'), qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(LaserScan, '/scan_raw', receive_scan, qos_profile_sensor_data))
    started = time.monotonic()
    interrupted = False
    try:
        while rclpy.ok() and time.monotonic()-started < args.duration:
            rclpy.spin_once(node, timeout_sec=max(0, min(0.2, args.duration-(time.monotonic()-started))))
    except KeyboardInterrupt:
        interrupted = True
    finally:
        elapsed = time.monotonic()-started
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    scan_stats['valid_ratio'] = scan_stats['valid_rays']/scan_stats['total_rays'] if scan_stats['total_rays'] else None
    complete = not interrupted and elapsed >= args.duration
    print(json.dumps(dict(requested_seconds=args.duration, elapsed_seconds=elapsed,
                          completed_window=complete,
                          poses={topic: state.report() for topic, state in poses.items()}, scan=scan_stats), indent=2))
    covered = all(poses[t].samples >= 2 and poses[t].last[0]-poses[t].first[0] >= 0.9*args.duration
                  for t in ('/odom_rf2o', '/odom'))
    return 0 if complete and covered else 2


if __name__ == '__main__':
    raise SystemExit(main())
