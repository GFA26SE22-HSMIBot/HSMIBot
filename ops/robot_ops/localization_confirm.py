"""One-shot client used only by attended ``robot-up --approve-live``.

The Gateway owns the actual guard. It accepts this request only while the configured measured START,
AMCL lifecycle, single AMCL pose publisher, fresh LiDAR data and map/base TF all agree. This client does
not publish a pose, send a Nav2 goal or grant a motor lease.
"""

import json
import sys
import time


def main():
    import rclpy
    from rclpy.node import Node
    from std_srvs.srv import SetBool

    result = dict(success=False, message='LOCALIZATION_SERVICE_UNAVAILABLE')
    rclpy.init(args=[])
    node = Node('hsmibot_robot_up_localization', enable_rosout=False, start_parameter_services=False)
    try:
        client = node.create_client(SetBool, '/full/verify_localization')
        if client.wait_for_service(timeout_sec=5.0):
            request = SetBool.Request()
            request.data = True
            future = client.call_async(request)
            deadline = time.monotonic() + 5.0
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if future.done() and future.result() is not None:
                response = future.result()
                result = dict(success=bool(response.success), message=str(response.message)[:200])
            else:
                result['message'] = 'LOCALIZATION_SERVICE_TIMEOUT'
        print(json.dumps(result, sort_keys=True))
        return 0 if result['success'] else 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
