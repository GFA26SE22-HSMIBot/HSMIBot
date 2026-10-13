#!/usr/bin/env python3
"""ROS 2 camera subscriber publishing CPU-bounded person detections.

Run with ROS system Python; delegate NCNN to a persistent AI-venv subprocess.
"""
import argparse
import base64
import json
import os
import select
import subprocess
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class VisionWorker(Node):
    """At most one inference at once; discard intermediate camera frames."""

    def __init__(self, args):
        super().__init__('hsmibot_vision_worker')
        self.args = args
        self._bridge = CvBridge()
        self._lock = threading.Lock()
        self._latest = None
        self._sequence = 0
        self._processed_sequence = 0
        self._stop = threading.Event()
        self._busy = False
        self._child = subprocess.Popen(
            [args.vision_python, '-u', args.server_script, '--model-dir', args.model_dir,
             '--threads', str(args.threads), '--confidence', str(args.confidence)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            bufsize=0, env={**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2'},
        )
        self._publisher = self.create_publisher(String, args.output_topic, 10)
        self._subscription = self.create_subscription(Image, args.camera_topic, self._on_image, 1)
        self._timer = self.create_timer(1.0 / args.fps, self._on_timer)
        self.get_logger().info('Vision Worker started at %.2f FPS (%s)' % (args.fps, args.output_topic))

    def _on_image(self, message):
        with self._lock:
            self._latest = message
            self._sequence += 1

    def _on_timer(self):
        with self._lock:
            if self._busy or self._latest is None or self._processed_sequence == self._sequence:
                return
            message = self._latest
            self._processed_sequence = self._sequence
            self._busy = True
        threading.Thread(target=self._process, args=(message,), daemon=True).start()

    def _process(self, message):
        started = time.monotonic()
        try:
            frame = self._bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            encoded, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not encoded:
                raise RuntimeError('JPEG encode failed')
            request = json.dumps({'jpeg_base64': base64.b64encode(jpeg).decode('ascii')}) + '\n'
            self._child.stdin.write(request.encode('ascii'))
            if not select.select([self._child.stdout], [], [], self.args.timeout)[0]:
                raise RuntimeError('Inference response timeout')
            response = self._child.stdout.readline()
            if not response:
                raise RuntimeError('Inference process terminated')
            payload = json.loads(response.decode('utf-8'))
            payload['camera_stamp'] = {'sec': message.header.stamp.sec,
                                       'nanosec': message.header.stamp.nanosec}
            payload['source_topic'] = self.args.camera_topic
            payload['published_at_unix_ms'] = int(time.time() * 1000)
            payload['pipeline_ms'] = round((time.monotonic() - started) * 1000, 2)
        except Exception as exc:
            payload = {'status': 'FAILED', 'error': str(exc),
                       'source_topic': self.args.camera_topic}
            self.get_logger().error(str(exc))
            if self._child.poll() is None:
                self._child.kill()
            # Stop processing after loss of the inference child; fail closed.
            self._stop.set()
        finally:
            with self._lock:
                self._busy = False
        if not self._stop.is_set() or payload['status'] == 'FAILED':
            output = String()
            output.data = json.dumps(payload, separators=(',', ':'))
            self._publisher.publish(output)
        if self._stop.is_set():
            self._timer.cancel()

    def close(self):
        self._stop.set()
        if self._child.poll() is None:
            self._child.terminate()
            try:
                self._child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._child.kill()
                self._child.wait(timeout=2)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--vision-python', default='/home/ubuntu/ros2_ws/vision/.venv/bin/python')
    p.add_argument('--server-script', default='/home/ubuntu/ros2_ws/vision/scripts/infer_person_server.py')
    p.add_argument('--model-dir', default='/home/ubuntu/ros2_ws/vision/models/person/yolo26n_ncnn_model')
    p.add_argument('--camera-topic', default='/aurora/rgb/image_raw')
    p.add_argument('--output-topic', default='/robot_agent/vision/person_detections')
    p.add_argument('--fps', type=float, default=3.0)
    p.add_argument('--threads', type=int, default=2)
    p.add_argument('--confidence', type=float, default=0.35)
    p.add_argument('--timeout', type=float, default=3.0)
    args = p.parse_args()
    if not 0 < args.fps <= 10 or not 1 <= args.threads <= 4 or not 0 < args.confidence < 1 or args.timeout <= 0:
        p.error('Invalid worker configuration')
    rclpy.init()
    node = VisionWorker(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
