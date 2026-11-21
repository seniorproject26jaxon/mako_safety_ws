"""Experimental proximity warning evaluator.

This is demonstration logic, not a validated surgical safety system.
Unsigned mesh distance cannot establish surgical clearance.
"""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String


class FP8000ProximityWarningNode(Node):
    def __init__(self):
        super().__init__("fp8000_proximity_warning_node")

        self.declare_parameter("warning_distance_mm", 10.0)
        self.declare_parameter("timeout_sec", 0.5)

        self.distance_mm = None
        self.distance_received = None
        self.status = None
        self.status_received = None
        self.last_state = None

        self.create_subscription(
            Float64, "/fp8000/proximity/distance_mm",
            self.on_distance, 10
        )
        self.create_subscription(
            String, "/fp8000/proximity/status",
            self.on_status, 10
        )

        self.state_pub = self.create_publisher(
            String, "/fp8000/proximity/warning_state", 10
        )

        self.create_timer(0.1, self.evaluate)
        self.get_logger().info(
            "Experimental FP8000 proximity-warning evaluator initialized."
        )

    def on_distance(self, msg):
        self.distance_mm = float(msg.data)
        self.distance_received = time.monotonic()

    def on_status(self, msg):
        self.status = msg.data
        self.status_received = time.monotonic()

    def evaluate(self):
        now = time.monotonic()
        timeout = float(self.get_parameter("timeout_sec").value)
        threshold = float(
            self.get_parameter("warning_distance_mm").value
        )

        fresh = (
            self.distance_received is not None
            and self.status_received is not None
            and now - self.distance_received <= timeout
            and now - self.status_received <= timeout
        )

        if (
            not fresh
            or self.status != "VALID"
            or self.distance_mm is None
            or not math.isfinite(self.distance_mm)
            or self.distance_mm < 0.0
        ):
            state = "INVALID"
        elif self.distance_mm <= threshold:
            state = "WARNING"
        else:
            state = "PERMITTED"

        self.state_pub.publish(String(data=state))

        if state != self.last_state:
            self.get_logger().info(f"Experimental proximity state: {state}")
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = FP8000ProximityWarningNode()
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
