"""Experimental distal femoral resection-plane visualization.

Research demonstration only. Not a clinically validated surgical plan.
"""

import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker
from scipy.spatial.transform import Rotation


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


class ExperimentalResectionPlaneNode(Node):
    def __init__(self):
        super().__init__("fp8000_resection_plane_node")

        self.declare_parameter("center_x_mm", 126.4)
        self.declare_parameter("center_y_mm", 1.9)
        self.declare_parameter("plane_z_mm", -176.5)
        self.declare_parameter("width_mm", 100.0)
        self.declare_parameter("height_mm", 80.0)
        self.declare_parameter("thickness_mm", 23.0)
        self.declare_parameter("tilt_x_deg", 3.0)
        self.declare_parameter("tilt_y_deg", 0.0)
        self.declare_parameter("tracking_timeout_sec", 0.5)

        self.tracker_to_mesh = np.array(
            REGISTRATION_VALUES
        ).reshape((4, 4), order="F")

        self.mesh_to_tracker = np.linalg.inv(
            self.tracker_to_mesh
        )

        self.tracking_valid = False
        self.last_tracking_time = None
        self.visible = False

        self.publisher = self.create_publisher(
            Marker, "/fp8000/experimental/resection_plane", 10
        )

        self.create_subscription(
            Bool,
            "/fp8000/live/femur_tracking_valid",
            self.on_tracking,
            10,
        )

        self.create_timer(0.1, self.publish_plane)

        self.get_logger().info(
            "Experimental femoral resection plane ready."
        )

    def on_tracking(self, msg):
        self.tracking_valid = bool(msg.data)
        self.last_tracking_time = time.monotonic()

        if not self.tracking_valid and self.visible:
            self.publish_delete()

    def make_marker(self, action):
        center_mesh = np.array([
            float(self.get_parameter("center_x_mm").value),
            float(self.get_parameter("center_y_mm").value),
            float(self.get_parameter("plane_z_mm").value),
            1.0,
        ])

        center_tracker = self.mesh_to_tracker @ center_mesh

        tilt_x = float(self.get_parameter("tilt_x_deg").value)
        tilt_y = float(self.get_parameter("tilt_y_deg").value)

        # Experimental rotations around mesh-frame X and Y.
        # These are not verified anatomical or mechanical axes.
        tilt_rotation = Rotation.from_euler(
            "xy", [tilt_x, tilt_y], degrees=True
        ).as_matrix()

        rotation_tracker = (
            self.mesh_to_tracker[:3, :3] @ tilt_rotation
        )
        quaternion = Rotation.from_matrix(
            rotation_tracker
        ).as_quat()

        marker = Marker()
        marker.header.frame_id = "fp8000_femur_tracker_frame"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "experimental_resection_plane"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = action

        marker.pose.position.x = float(center_tracker[0] / 1000.0)
        marker.pose.position.y = float(center_tracker[1] / 1000.0)
        marker.pose.position.z = float(center_tracker[2] / 1000.0)

        marker.pose.orientation.x = float(quaternion[0])
        marker.pose.orientation.y = float(quaternion[1])
        marker.pose.orientation.z = float(quaternion[2])
        marker.pose.orientation.w = float(quaternion[3])

        marker.scale.x = float(
            self.get_parameter("width_mm").value
        ) / 1000.0
        marker.scale.y = float(
            self.get_parameter("height_mm").value
        ) / 1000.0
        marker.scale.z = float(
            self.get_parameter("thickness_mm").value
        ) / 1000.0

        marker.color.r = 0.0
        marker.color.g = 0.8
        marker.color.b = 1.0
        marker.color.a = 0.35

        return marker

    def publish_delete(self):
        self.publisher.publish(self.make_marker(Marker.DELETE))
        self.visible = False

    def publish_plane(self):
        timeout = float(
            self.get_parameter("tracking_timeout_sec").value
        )

        valid = (
            self.tracking_valid
            and self.last_tracking_time is not None
            and time.monotonic() - self.last_tracking_time <= timeout
        )

        if not valid:
            if self.visible:
                self.publish_delete()
            return

        self.publisher.publish(self.make_marker(Marker.ADD))
        self.visible = True


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentalResectionPlaneNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.visible:
            node.publish_delete()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
