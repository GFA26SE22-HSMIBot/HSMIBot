"""Read-only ROS sources on the existing Gateway node; no publishers/services."""

from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from robot_gateway.map_extension import MapExtension


class MapRosBridge:
    def __init__(self, node, config):
        self.node, self.config = node, config
        self.extension = self.listener = self.timer = None
        self.subscriptions = []
        try:
            self.extension = MapExtension(config,node.log)
            self.buffer = Buffer(cache_time=Duration(seconds=5))
            self.listener = TransformListener(self.buffer,node,spin_thread=False)
            qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.subscriptions.append(node.create_subscription(OccupancyGrid,config.map_topic,
                self.extension.offer_grid,qos))
            self.subscriptions.append(node.create_subscription(Path,config.map_path_topic,
                self.extension.offer_path,1))
            self.timer = node.create_timer(config.map_pose_interval,self.tick)
        except BaseException:
            self.close()
            raise

    def tick(self):
        now = self.node.get_clock().now().nanoseconds/1e9
        try:
            transform = self.buffer.lookup_transform(self.config.map_frame,self.config.map_base_frame,
                Time(),timeout=Duration(seconds=0))
            self.extension.observe_transform(transform,now)
        except Exception:
            self.extension.observe_transform(None,now,'TF_UNAVAILABLE')

    def close(self):
        if self.timer is not None:
            self.node.destroy_timer(self.timer); self.timer = None
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)
        self.subscriptions.clear()
        if self.listener is not None:
            self.listener.unregister(); self.listener = None
        if self.extension is not None:
            self.extension.close(); self.extension = None
