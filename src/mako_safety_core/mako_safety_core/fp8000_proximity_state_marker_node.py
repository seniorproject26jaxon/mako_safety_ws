"""RViz indicator for experimental FP8000 proximity monitoring."""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class ProximityStateMarkerNode(Node):
    def __init__(self):
        super().__init__("fp8000_proximity_state_marker_node")

        self.declare_parameter("timeout_sec", 0.5)
        self.declare_parameter("camera_frame", "fp8000_camera_frame")

        self.state = "INVALID"
        self.last_update = None

        self.create_subscription(
            String,
            "/fp8000/proximity/warning_state",
            self.on_state,
            10,
        )

        self.marker_pub = self.create_publisher(
            Marker,
            "/fp8000/proximity/state_marker",
            10,
        )

        self.create_timer(0.1, self.publish_marker)
        self.get_logger().info(
            "Experimental proximity RViz indicator started."
        )

    def on_state(self, msg):
        self.state = msg.data
        self.last_update = time.monotonic()

    def publish_marker(self):
        timeout = float(self.get_parameter("timeout_sec").value)

        fresh = (
            self.last_update is not None
            and time.monotonic() - self.last_update <= timeout
        )

        state = self.state if fresh else "INVALID"

        colors = {
            "PERMITTED": (0.2, 1.0, 0.2),
            "WARNING": (1.0, 0.75, 0.1),
            "INVALID": (0.65, 0.65, 0.65),
        }

        labels = {
            "PERMITTED": "PROXIMITY CLEAR",
            "WARNING": "PROXIMITY WARNING",
            "INVALID": "PROXIMITY INVALID",
        }

        if state not in colors:
            state = "INVALID"

        marker = Marker()
        marker.header.frame_id = str(
            self.get_parameter("camera_frame").value
        )
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "fp8000_experimental_proximity_state"
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = -0.4
        marker.scale.z = 0.020

        r, g, b = colors[state]
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = 1.0

        marker.text = (
            "PROXIMITY: " + labels[state]
        )

        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = ProximityStateMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
