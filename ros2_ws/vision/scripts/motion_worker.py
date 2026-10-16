#!/usr/bin/env python3
"""Independent low-CPU ROS2 scene-motion monitor; no AI subprocess needed.

Sensitive to moving camera/screens/lighting. Keep robot stationary for evaluation.
"""
import argparse
import json
import time

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from motion_core import FrameMotionDetector


class MotionWorker(Node):
    def __init__(self, args):
        super().__init__('hsmibot_motion_worker')
        self._args = args
        self._bridge = CvBridge()
        self._detector = FrameMotionDetector(args.pixel_threshold,
                                              args.changed_fraction_threshold)
        self._last = None
        self._sequence = 0
        self._sample_sequence = 0
        self._sub = self.create_subscription(Image, args.camera_topic,
                                              self._on_frame, 1)
        self._publisher = self.create_publisher(String, args.output_topic, 10)
        self._timer = self.create_timer(1.0 / args.fps, self._process)
        self.get_logger().info('Motion Worker started at %.2f FPS' % args.fps)

    def _on_frame(self, msg):
        self._last = msg
        self._sequence += 1

    def _process(self):
        if self._last is None or self._sample_sequence == self._sequence:
            return
        msg = self._last
        self._sample_sequence = self._sequence
        start = time.monotonic()
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            result = self._detector.measure(bgr)
            elapsed_ms = round((time.monotonic() - start) * 1000, 2)
            payload = {
                'status': 'SUCCEEDED', 'model': 'frame_diff_v1',
                'image_width': int(bgr.shape[1]), 'image_height': int(bgr.shape[0]),
                'inference_ms': elapsed_ms, 'motion_score': result['changed_fraction'],
                'motion_detected': result['motion_detected'],
                'analysis_ready': result['analysis_ready'],
                'reason': result['reason'],
                'changed_fraction_threshold': self._args.changed_fraction_threshold,
                'camera_motion_sensitive': True,
                'camera_stamp': {'sec': msg.header.stamp.sec,
                                 'nanosec': msg.header.stamp.nanosec},
                'source_topic': self._args.camera_topic,
            }
        except Exception as exc:
            payload = {'status': 'FAILED', 'model': 'frame_diff_v1',
                       'error': str(exc), 'source_topic': self._args.camera_topic}
        payload['pipeline_ms'] = round((time.monotonic()-start)*1000, 2)
        payload['published_at_unix_ms'] = int(time.time()*1000)
        self._publisher.publish(String(data=json.dumps(payload, separators=(',', ':'))))


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--camera-topic', default='/aurora/rgb/image_raw')
    p.add_argument('--output-topic', default='/robot_agent/vision/motion_detections')
    p.add_argument('--fps', type=float, default=2.0)
    p.add_argument('--pixel-threshold', type=int, default=25)
    p.add_argument('--changed-fraction-threshold', type=float, default=0.025)
    args = p.parse_args()
    if not 0 < args.fps <= 5:
        p.error('fps must be > 0 and <= 5')
    try:
        FrameMotionDetector(args.pixel_threshold, args.changed_fraction_threshold)
    except ValueError as exc:
        p.error(str(exc))
    rclpy.init()
    node = MotionWorker(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
