"""Prototype deterministic constraint evaluator for FP8000 data."""

import math
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String

from .constraint_logic import evaluate_constraints


class DeterministicConstraintEvaluatorNode(Node):
    def __init__(self):
        super().__init__("deterministic_constraint_evaluator_node")

        self.declare_parameter("warning_distance_mm", 10.0)
        self.declare_parameter("timeout_sec", 0.5)

        self.distance_mm = None
        self.distance_time = None
        self.tracking_status = None
        self.status_time = None
        self.last_result = None

        self.create_subscription(
            Float64, "/fp8000/proximity/distance_mm",
            self.on_distance, 10
        )
        self.create_subscription(
            String, "/fp8000/proximity/status",
            self.on_status, 10
        )

        self.state_pub = self.create_publisher(
            String, "/safety/deterministic_state", 10
        )
        self.reason_pub = self.create_publisher(
            String, "/safety/deterministic_reason", 10
        )

        self.create_timer(0.1, self.evaluate)
        self.get_logger().info("Deterministic constraint evaluator started.")

    def on_distance(self, msg):
        self.distance_mm = float(msg.data)
        self.distance_time = time.monotonic()

    def on_status(self, msg):
        self.tracking_status = msg.data
        self.status_time = time.monotonic()

    def evaluate(self):
        now = time.monotonic()
        timeout = float(self.get_parameter("timeout_sec").value)
        threshold = float(
            self.get_parameter("warning_distance_mm").value
        )

        fresh = (
            self.distance_time is not None
            and self.status_time is not None
            and now - self.distance_time <= timeout
            and now - self.status_time <= timeout
        )

        evidence_valid = (
            fresh
            and self.tracking_status == "VALID"
            and self.distance_mm is not None
            and math.isfinite(self.distance_mm)
            and self.distance_mm >= 0.0
        )

        hard_checks = {
            "signed_boundary_violation": None
        }
        warning_checks = {
            "surface_proximity": (
                self.distance_mm <= threshold
                if evidence_valid else None
            )
        }

        state, reasons = evaluate_constraints(
            evidence_valid, hard_checks, warning_checks
        )

        self.state_pub.publish(String(data=state))
        self.reason_pub.publish(String(data=", ".join(reasons)))

        result = (state, tuple(reasons))
        if result != self.last_result:
            self.get_logger().info(
                f"State: {state} | Reasons: {reasons}"
            )
            self.last_result = result


def main(args=None):
    rclpy.init(args=args)
    node = DeterministicConstraintEvaluatorNode()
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
