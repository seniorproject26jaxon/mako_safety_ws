"""Experimental live FP8000 resection-region classification.

Geometric classification only; NOT surgical cutting authorization.
"""

import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from mako_safety_core.cutting_corridor_geometry import signed_box_clearance_mm
from mako_safety_core.mesh_geometry import transform_point


REGISTRATION_VALUES = [
    0.973506027978096, -0.06477707750950688,
    -0.21929419445042866, 0,
    -0.0749472128379753, -0.9964489908142831,
    -0.03837087428039845, 0,
    -0.21602992565418802, 0.053789766076365285,
    -0.9749039605455105, 0,
    196.04988419676994, -111.50120232812357,
    -23.861396551224143, 1,
]

COLORS = {
    "INSIDE": (0.1, 0.9, 0.2),
    "NEAR_BOUNDARY": (1.0, 0.75, 0.0),
    "OUTSIDE": (1.0, 0.1, 0.1),
    "INVALID": (0.6, 0.6, 0.6),
}


class FP8000CorridorEvaluatorNode(Node):
    def __init__(self):
        super().__init__("fp8000_corridor_evaluator_node")

        self.camera_frame = "fp8000_camera_frame"
        self.femur_frame = "fp8000_femur_tracker_frame"

        defaults = {
            "center_x_mm": 126.4,
            "center_y_mm": 1.9,
            "plane_z_mm": -176.5,
            "width_mm": 100.0,
            "height_mm": 80.0,
            "thickness_mm": 23.0,
            "tilt_x_deg": 3.0,
            "tilt_y_deg": 0.0,
            "warning_margin_mm": 5.0,
            "tracking_timeout_sec": 0.5,
            "marker_hold_sec": 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.center = np.array([
            self.param("center_x_mm"),
            self.param("center_y_mm"),
            self.param("plane_z_mm"),
        ])
        self.half_extents = np.array([
            self.param("width_mm"),
            self.param("height_mm"),
            self.param("thickness_mm"),
        ]) / 2.0

        self.rotation = Rotation.from_euler(
            "xy",
            [self.param("tilt_x_deg"), self.param("tilt_y_deg")],
            degrees=True,
        ).as_matrix()

        self.margin = self.param("warning_margin_mm")
        self.timeout = self.param("tracking_timeout_sec")
        self.marker_hold_sec = self.param("marker_hold_sec")

        if (
            not np.all(np.isfinite(self.center))
            or not np.all(np.isfinite(self.half_extents))
            or np.any(self.half_extents <= 0)
            or not np.isfinite(self.margin)
            or self.margin < 0
            or not np.isfinite(self.timeout)
            or self.timeout <= 0
            or not np.isfinite(self.marker_hold_sec)
            or self.marker_hold_sec < 0
        ):
            raise ValueError("Invalid corridor dimensions or thresholds.")

        self.tracker_to_mesh = np.array(
            REGISTRATION_VALUES
        ).reshape((4, 4), order="F")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.probe_valid = False
        self.femur_valid = False
        self.probe_valid_time = None
        self.femur_valid_time = None
        self.latest_tip = None
        self.latest_tip_time = None
        self.last_state = None
        self.last_valid_tracker_point = None
        self.last_valid_marker_time = None
        self.invalid_since = None

        self.create_subscription(
            Bool, "/fp8000/live/probe_tracking_valid",
            self.on_probe_valid, 10
        )
        self.create_subscription(
            Bool, "/fp8000/live/femur_tracking_valid",
            self.on_femur_valid, 10
        )
        self.create_subscription(
            PoseStamped, "/fp8000/live/probe_tip_pose",
            self.on_tip, 10
        )

        self.state_pub = self.create_publisher(
            String, "/fp8000/experimental/corridor_state", 10
        )
        self.clearance_pub = self.create_publisher(
            Float64, "/fp8000/experimental/corridor_clearance_mm", 10
        )
        self.marker_pub = self.create_publisher(
            MarkerArray, "/fp8000/experimental/corridor_probe_markers", 10
        )

        self.create_timer(0.1, self.evaluate)

        self.get_logger().info(
            "Experimental corridor evaluator initialized "
            "(geometric classification only)."
        )

    def param(self, name):
        return float(self.get_parameter(name).value)

    def on_probe_valid(self, msg):
        self.probe_valid = bool(msg.data)
        self.probe_valid_time = time.monotonic()
        if not self.probe_valid:
            self.latest_tip = None
            self.latest_tip_time = None

    def on_femur_valid(self, msg):
        self.femur_valid = bool(msg.data)
        self.femur_valid_time = time.monotonic()

    def on_tip(self, msg):
        self.latest_tip = msg
        self.latest_tip_time = time.monotonic()

    def publish_markers(
        self, state, tracker_point_m=None, clearance=None, stale=False
    ):
        markers = MarkerArray()
        color = COLORS[state]

        for marker_id, marker_type in [
            (0, Marker.SPHERE),
            (1, Marker.TEXT_VIEW_FACING),
        ]:
            marker = Marker()
            marker.header.frame_id = self.femur_frame
            # Visualization only: use the latest available TF.
            # Measurement-time TF validation remains unchanged.
            marker.header.stamp = rclpy.time.Time().to_msg()
            marker.ns = "experimental_corridor_probe"
            marker.id = marker_id
            marker.type = marker_type
            marker.pose.orientation.w = 1.0

            if tracker_point_m is None:
                marker.action = Marker.DELETE
            else:
                marker.action = Marker.ADD
                marker.pose.position.x = float(tracker_point_m[0])
                marker.pose.position.y = float(tracker_point_m[1])
                marker.pose.position.z = float(tracker_point_m[2])

                if marker_type == Marker.SPHERE:
                    marker.scale.x = 0.012
                    marker.scale.y = 0.012
                    marker.scale.z = 0.012
                else:
                    marker.pose.position.z += 0.055
                    marker.scale.z = 0.018
                    if stale:
                        marker.text = "CORRIDOR: INVALID - LAST KNOWN"
                    else:
                        marker.text = (
                            f"CORRIDOR: {state} "
                            f"({clearance:+.1f} mm)"
                        )

                marker.color.r = color[0]
                marker.color.g = color[1]
                marker.color.b = color[2]
                marker.color.a = 1.0

            markers.markers.append(marker)

        self.marker_pub.publish(markers)

    def invalidate(self, reason):
        self.state_pub.publish(String(data="INVALID"))
        self.clearance_pub.publish(Float64(data=float("nan")))
        now = time.monotonic()

        if self.invalid_since is None:
            self.invalid_since = now

        hold_active = (
            self.last_valid_tracker_point is not None
            and now - self.invalid_since <= self.marker_hold_sec
        )

        if hold_active:
            self.publish_markers(
                "INVALID",
                self.last_valid_tracker_point,
                stale=True,
            )
        else:
            self.publish_markers("INVALID")

        if self.last_state != ("INVALID", reason):
            self.get_logger().warning(f"INVALID: {reason}")
            self.last_state = ("INVALID", reason)

    def evaluate(self):
        now = time.monotonic()

        if (
            not self.probe_valid
            or not self.femur_valid
            or self.probe_valid_time is None
            or self.femur_valid_time is None
        ):
            self.invalidate("waiting for valid probe and femur tracking")
            return

        if (
            now - self.probe_valid_time > self.timeout
            or now - self.femur_valid_time > self.timeout
        ):
            self.invalidate("tracking validity stale")
            return

        if self.latest_tip is None or self.latest_tip_time is None:
            self.invalidate("waiting for probe-tip pose")
            return

        if now - self.latest_tip_time > self.timeout:
            self.invalidate("probe-tip pose stale")
            return

        tip = self.latest_tip

        if tip.header.frame_id != self.camera_frame:
            self.invalidate("unexpected probe-tip frame")
            return

        stamp = tip.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            self.invalidate("zero probe-tip timestamp")
            return

        measurement_time = rclpy.time.Time.from_msg(stamp)
        age = (
            self.get_clock().now() - measurement_time
        ).nanoseconds / 1e9

        if age > self.timeout or age < -0.05:
            self.invalidate("probe-tip timestamp stale or future-dated")
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.femur_frame,
                self.camera_frame,
                measurement_time,
            )
        except TransformException:
            self.invalidate("femur transform unavailable")
            return

        tf_age = (
            self.get_clock().now()
            - rclpy.time.Time.from_msg(tf.header.stamp)
        ).nanoseconds / 1e9

        if tf_age > self.timeout or tf_age < -0.05:
            self.invalidate("femur transform stale")
            return

        camera_point_m = np.array([
            tip.pose.position.x,
            tip.pose.position.y,
            tip.pose.position.z,
        ])
        translation_m = np.array([
            tf.transform.translation.x,
            tf.transform.translation.y,
            tf.transform.translation.z,
        ])
        quaternion = np.array([
            tf.transform.rotation.x,
            tf.transform.rotation.y,
            tf.transform.rotation.z,
            tf.transform.rotation.w,
        ])

        if (
            not np.all(np.isfinite(camera_point_m))
            or not np.all(np.isfinite(translation_m))
            or not np.all(np.isfinite(quaternion))
            or np.linalg.norm(quaternion) < 1e-8
        ):
            self.invalidate("invalid transform data")
            return

        try:
            tracker_point_m = (
                Rotation.from_quat(quaternion).apply(camera_point_m)
                + translation_m
            )
            mesh_point_mm = transform_point(
                tracker_point_m * 1000.0,
                self.tracker_to_mesh,
            )
            clearance = signed_box_clearance_mm(
                mesh_point_mm,
                self.center,
                self.half_extents,
                self.rotation,
            )
        except (ValueError, RuntimeError) as exc:
            self.invalidate(f"geometry error: {exc}")
            return

        if clearance < 0:
            state = "OUTSIDE"
        elif clearance <= self.margin:
            state = "NEAR_BOUNDARY"
        else:
            state = "INSIDE"

        self.state_pub.publish(String(data=state))
        self.clearance_pub.publish(Float64(data=clearance))
        self.invalid_since = None
        self.last_valid_tracker_point = tracker_point_m.copy()
        self.last_valid_marker_time = time.monotonic()
        self.publish_markers(state, tracker_point_m, clearance)

        if self.last_state != (state, None):
            self.get_logger().info(
                f"{state}: signed clearance {clearance:+.1f} mm"
            )
            self.last_state = (state, None)


def main(args=None):
    rclpy.init(args=args)
    node = FP8000CorridorEvaluatorNode()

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
