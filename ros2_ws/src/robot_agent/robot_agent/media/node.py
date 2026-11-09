"""Opt-in independent JPEG worker, separate from FULL Gateway and Mission nodes."""

import argparse
import json
import os
from pathlib import Path
import threading
import time

from robot_agent.adapters.media_upload import MediaUploader
from robot_agent.media.capture_api_client import CaptureApiClient
from robot_agent.media.local_media_store import LocalMediaStore, StorageRootLock, validate_ssd, sync_directory
from robot_agent.media.media_journal import MediaJournal
from robot_agent.media.runtime import CaptureRuntime
from robot_agent.media.supervision import RuntimeHealth, STATUS_TOPIC


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', default=os.environ.get('HSMIBOT_CAPTURE_ROOT'))
    parser.add_argument('--ssd-mount', default=os.environ.get('HSMIBOT_CAPTURE_SSD_MOUNT'))
    parser.add_argument('--ai', choices=('scrfd', 'disabled'), default=os.environ.get('HSMIBOT_CAPTURE_AI', 'scrfd'))
    parser.add_argument('--poll-seconds', type=float, default=os.environ.get('HSMIBOT_CAPTURE_POLL_SECONDS', '5'))
    parser.add_argument('--preflight-only', action='store_true')
    options = parser.parse_args(args)
    if not options.root or not options.ssd_mount or not 1 <= options.poll_seconds <= 60:
        parser.error('Explicit --root, --ssd-mount and poll interval 1..60 seconds required')
    validate_ssd(options.root, options.ssd_mount)
    uploader = MediaUploader.from_env(attempts=1)
    if uploader is None:
        parser.error('Configure HSMIBOT_MEDIA_UPLOAD_URL/ROBOT_ID and Gateway key')
    if options.preflight_only:
        print('CAPTURE_PREFLIGHT=PASS mount/config; no camera, journal, AI or HTTP acceptance implied')
        return

    root = Path(options.root)
    root.mkdir(parents=True, exist_ok=True, mode=0o700)
    sync_directory(root.parent)
    # Acquire before initializing/mutating the store or journal.
    lock = StorageRootLock(root)
    journal = camera = detector = node = spin = None
    try:
        store = LocalMediaStore(root)
        journal = MediaJournal(root)
        journal.bind_backend(uploader._origin, uploader._robot_id)
        api = CaptureApiClient(uploader._origin, uploader._robot_id, uploader._key)
        import rclpy
        from rclpy.node import Node
        from robot_agent.adapters.ros_camera import RosCameraAdapter
        rclpy.init(args=[])
        node = Node('robot_media_capture', enable_rosout=False, start_parameter_services=False)
        from std_msgs.msg import String
        health = RuntimeHealth()
        publisher = node.create_publisher(String, STATUS_TOPIC, 10)
        node.create_timer(1.0, lambda: publisher.publish(String(data=json.dumps(health.snapshot(store)))))
        camera = RosCameraAdapter(node)
        processor = None
        if options.ai == 'scrfd':
            from robot_agent.adapters.face_detector_client import FaceDetectorClient
            from robot_agent.media.media_ai_worker import LocalFaceProcessor
            detector = FaceDetectorClient()
            processor = LocalFaceProcessor(detector)
        worker = CaptureRuntime(api, journal, store, camera, uploader, processor,
                                log=node.get_logger().warning, keep_running=rclpy.ok, progress=health.progressed)
        spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        spin.start()
        while rclpy.ok():
            worker.tick()
            health.progressed()
            time.sleep(options.poll_seconds)
    except KeyboardInterrupt:
        pass
    finally:
        if camera:
            camera.close()
        if detector:
            detector.close()
        if node:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
            if spin:
                spin.join(timeout=10)
            node.destroy_node()
        if journal:
            journal.close()
        lock.close()


if __name__ == '__main__':
    main()
