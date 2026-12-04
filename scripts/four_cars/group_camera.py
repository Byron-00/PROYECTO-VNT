import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

NAMES = (
    "ego_racecar",
    "opp_racecar",
    "opp2_racecar",
    "opp3_racecar",
)

class GroupCamera(Node):
    def __init__(self):
        super().__init__("four_car_group_camera")
        self.samples = {}
        self.broadcaster = TransformBroadcaster(self)
        self.subscriptions_group = [
            self.create_subscription(
                Odometry,
                f"/{name}/odom",
                lambda msg, name=name: self.receive(name, msg),
                10,
            )
            for name in NAMES
        ]
        print("Cámara de grupo activa. Target Frame: four_car_group", flush=True)

    def receive(self, name, msg):
        p = msg.pose.pose.position
        if msg.header.frame_id != "map":
            return
        if not all(math.isfinite(v) for v in (p.x, p.y)):
            return

        stamp = msg.header.stamp
        key = (stamp.sec, stamp.nanosec)
        group = self.samples.setdefault(key, {})
        group[name] = (p.x, p.y)

        if len(group) == 4:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = "map"
            transform.child_frame_id = "four_car_group"
            transform.transform.translation.x = sum(v[0] for v in group.values()) / 4
            transform.transform.translation.y = sum(v[1] for v in group.values()) / 4
            transform.transform.rotation.w = 1.0
            self.broadcaster.sendTransform(transform)
            del self.samples[key]

        while len(self.samples) > 8:
            del self.samples[next(iter(self.samples))]

rclpy.init()
node = GroupCamera()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
