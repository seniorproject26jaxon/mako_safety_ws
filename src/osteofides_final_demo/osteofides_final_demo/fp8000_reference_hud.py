"""Display the bench corridor decision without recomputing it."""

from copy import deepcopy
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class ReferenceHud(Node):
    def __init__(self):
        super().__init__("fp8000_reference_hud")
        self.declare_parameter("hud_position_m", [0.10, -0.10, 0.13])
        self.latest = None
        self.received = None
        self.template = None
        self.create_subscription(
            MarkerArray, "/osteofides/demo/hud_template_markers",
            self.on_template, 10,
        )
        self.create_subscription(
            String, "/osteofides/demo/corridor_decision", self.on_decision, 10,
        )
        self.markers = self.create_publisher(
            MarkerArray, "/osteofides/demo/reference_hud_markers", 10,
        )
        self.create_timer(0.1, self.publish_hud)

    def on_decision(self, msg):
        try:
            report = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(report, dict):
            self.latest = report
            self.received = time.monotonic()

    def on_template(self, msg):
        self.template = next(
            (marker for marker in msg.markers
             if marker.ns == "hud" and marker.id == 6
             and marker.type == Marker.TEXT_VIEW_FACING),
            None,
        )

    def publish_hud(self):
        if self.template is None:
            return
        report = self.latest
        state = "UNAVAILABLE"
        lines = ["STATE: UNAVAILABLE"]

        if report is None:
            lines.append("WAITING FOR DECISION")
        elif time.monotonic() - self.received > 0.5:
            lines.append("DECISION STREAM STALE")
        else:
            state = report.get("state", "UNAVAILABLE")
            latched = " (LATCHED)" if report.get("halt_latched") else ""
            lines[0] = f"STATE: {state}{latched}"
            if report.get("valid"):
                geometry = report.get("geometry_state")
                if geometry and geometry != state:
                    lines.append(f"GEOMETRY: {geometry}")
                shaft = report.get("shaft_clearance_from_nominal_mm")
                if shaft is not None:
                    lines.append(f"SHAFT: {shaft:+.2f} mm")
            else:
                lines.append("MEASUREMENT UNAVAILABLE")

            scale = report.get("bench_intervention", {}).get("speed_scale")
            if scale is not None:
                lines.append(f"SCALE: {scale:.0%}")

        lines.append("FP8000 BENCH ONLY")

        marker = deepcopy(self.template)
        marker.header.frame_id = "fp8000_femur_tracker_frame"
        marker.header.stamp.sec = 0
        marker.header.stamp.nanosec = 0
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (
            self.get_parameter("hud_position_m").value
        )
        marker.color.r, marker.color.g, marker.color.b = {
            "HALT": (1.0, 0.25, 0.25),
            "WARNING": (1.0, 0.8, 0.2),
            "NORMAL": (0.85, 0.95, 1.0),
        }.get(state, (0.8, 0.8, 0.8))
        marker.color.a = 1.0
        marker.scale.x = marker.scale.z / 3.0
        marker.text = "\n".join(lines)
        self.markers.publish(MarkerArray(markers=[marker]))


def main():
    rclpy.init()
    node = ReferenceHud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
