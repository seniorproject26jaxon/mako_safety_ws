"""Experimental FP8000 probe-tip to femur-mesh proximity monitor.

Unsigned surface distance is not a validated surgical safety clearance.
"""

import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from mako_safety_core.mesh_geometry import (
    load_meshlib_ply,
    nearest_surface_point,
    transform_point,
)


class FP8000SurfaceDistanceNode(Node):
    def __init__(self):
        super().__init__("fp8000_surface_distance_node")

        self.femur_frame = "fp8000_femur_tracker_frame"
        self.camera_frame = "fp8000_camera_frame"

        self.declare_parameter("tracking_timeout_sec", 0.5)
        self.timeout = float(
            self.get_parameter("tracking_timeout_sec").value
        )
        if not np.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("tracking_timeout_sec must be positive.")

        mesh_path = (
            Path(get_package_share_directory("mako_hardware_bridge"))
            / "meshes"
            / "femur.ply"
        )
        self.mesh = load_meshlib_ply(mesh_path)

        # Provisional orange registration candidate.
        # Sponsor-derived calibration; NOT physically validated.
        values = [
            0.973506027978096, -0.06477707750950688,
            -0.21929419445042866, 0,
            -0.0749472128379753, -0.9964489908142831,
            -0.03837087428039845, 0,
            -0.21602992565418802, 0.053789766076365285,
            -0.9749039605455105, 0,
            196.04988419676994, -111.50120232812357,
            -23.861396551224143, 1,
        ]
        self.tracker_to_mesh = np.array(values).reshape(
            (4, 4), order="F"
        )
        self.mesh_to_tracker = np.linalg.inv(self.tracker_to_mesh)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.probe_valid = False
        self.femur_valid = False
        self.probe_valid_seen = False
        self.femur_valid_seen = False
        self.last_probe_validity_time = None
        self.last_femur_validity_time = None
        self.latest_tip = None
        self.latest_tip_received = None
        self.last_status = None
        self.marker_visible = False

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

        self.distance_pub = self.create_publisher(
            Float64, "/fp8000/proximity/distance_mm", 10
        )
        self.status_pub = self.create_publisher(
            String, "/fp8000/proximity/status", 10
        )
        self.marker_pub = self.create_publisher(
            Marker, "/fp8000/proximity/closest_point_marker", 10
        )

        self.label_pub = self.create_publisher(
            Marker, "/fp8000/proximity/distance_label", 10
        )

        self.create_timer(0.1, self.evaluate)
        self.get_logger().info(
            "FP8000 experimental surface-distance monitor initialized."
        )

    def on_probe_valid(self, msg):
        self.probe_valid = bool(msg.data)
        self.probe_valid_seen = True
        self.last_probe_validity_time = time.monotonic()
        if not self.probe_valid:
            self.latest_tip = None
            self.latest_tip_received = None

    def on_femur_valid(self, msg):
        self.femur_valid = bool(msg.data)
        self.femur_valid_seen = True
        self.last_femur_validity_time = time.monotonic()

    def on_tip(self, msg):
        self.latest_tip = msg
        self.latest_tip_received = time.monotonic()

    def publish_distance_label(self, text, position=None, valid=False):
        marker = Marker()
        marker.header.frame_id = (
            self.femur_frame if valid else self.camera_frame
        )
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "fp8000_distance_label"
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0

        if valid and position is not None:
            marker.pose.position.x = float(position[0])
            marker.pose.position.y = float(position[1])
            marker.pose.position.z = float(position[2]) + 0.035
        else:
            marker.pose.position.x = 0.0
            marker.pose.position.y = 0.0
            marker.pose.position.z = -0.5

        marker.scale.z = 0.015
        marker.color.r = 0.2 if valid else 0.65
        marker.color.g = 1.0 if valid else 0.65
        marker.color.b = 0.2 if valid else 0.65
        marker.color.a = 1.0
        marker.text = text
        self.label_pub.publish(marker)

    def invalidate(self, reason):
        self.distance_pub.publish(Float64(data=float("nan")))
        status = f"INVALID: {reason}"
        self.status_pub.publish(String(data=status))
        self.publish_distance_label("TRACKING INVALID")

        if status != self.last_status:
            self.get_logger().warning(status)
            self.last_status = status

        if self.marker_visible:
            marker = Marker()
            marker.header.frame_id = self.femur_frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "fp8000_closest_surface"
            marker.id = 0
            marker.action = Marker.DELETE
            self.marker_pub.publish(marker)
            self.marker_visible = False

    def evaluate(self):
        now_monotonic = time.monotonic()

        if not self.probe_valid_seen or not self.femur_valid_seen:
            self.invalidate("waiting for tracking validity")
            return

        if not self.probe_valid or not self.femur_valid:
            self.invalidate("probe or femur tracking lost")
            return

        if (
            self.last_probe_validity_time is None
            or self.last_femur_validity_time is None
            or now_monotonic - self.last_probe_validity_time > self.timeout
            or now_monotonic - self.last_femur_validity_time > self.timeout
        ):
            self.invalidate("tracking validity stale")
            return

        if self.latest_tip is None or self.latest_tip_received is None:
            self.invalidate("waiting for probe-tip pose")
            return

        if now_monotonic - self.latest_tip_received > self.timeout:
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

        pose_age = (
            self.get_clock().now()
            - rclpy.time.Time.from_msg(stamp)
        ).nanoseconds / 1e9

        if pose_age > self.timeout or pose_age < -0.05:
            self.invalidate("probe-tip timestamp stale or future-dated")
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.femur_frame,
                self.camera_frame,
                rclpy.time.Time.from_msg(stamp),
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
            self.invalidate("non-finite or invalid transform")
            return

        try:
            rotation = Rotation.from_quat(quaternion)
            tracker_point_m = (
                rotation.apply(camera_point_m) + translation_m
            )

            mesh_point_mm = transform_point(
                tracker_point_m * 1000.0,
                self.tracker_to_mesh,
            )

            closest_mm, distance_mm, _ = nearest_surface_point(
                self.mesh, mesh_point_mm
            )

            closest_tracker_mm = transform_point(
                closest_mm, self.mesh_to_tracker
            )
        except (ValueError, RuntimeError) as exc:
            self.invalidate(f"geometry error: {exc}")
            return

        self.distance_pub.publish(Float64(data=distance_mm))
        self.status_pub.publish(String(data="VALID"))
        self.last_status = "VALID"

        marker = Marker()
        marker.header.frame_id = self.femur_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "fp8000_closest_surface"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(closest_tracker_mm[0] / 1000.0)
        marker.pose.position.y = float(closest_tracker_mm[1] / 1000.0)
        marker.pose.position.z = float(closest_tracker_mm[2] / 1000.0)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.008
        marker.scale.y = 0.008
        marker.scale.z = 0.008
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)
        self.marker_visible = True
        self.publish_distance_label(
            f"Distance: {distance_mm:.1f} mm",
            position=closest_tracker_mm / 1000.0,
            valid=True,
        )


def main(args=None):
    rclpy.init(args=args)
    node = FP8000SurfaceDistanceNode()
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
