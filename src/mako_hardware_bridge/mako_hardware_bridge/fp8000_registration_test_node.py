
import os

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker
from ament_index_python.packages import get_package_share_directory


class RegistrationTestNode(Node):
    def __init__(self):
        super().__init__("fp8000_registration_test_node")

        self.publisher = self.create_publisher(
            Marker, "/fp8000/registration_candidates", 10
        )

        self.create_subscription(
            Bool,
            "/fp8000/live/femur_tracking_valid",
            self.tracking_callback,
            10,
        )

        package_dir = get_package_share_directory(
            "mako_hardware_bridge"
        )
        self.mesh_path = "file://" + os.path.join(
            package_dir, "meshes", "femur.ply"
        )

        # Sponsor-supplied final registration matrix.
        # Serialized in column-major order.
        values = [
            0.973506027978096,
            -0.06477707750950688,
            -0.21929419445042866,
            0,
            -0.0749472128379753,
            -0.9964489908142831,
            -0.03837087428039845,
            0,
            -0.21602992565418802,
            0.053789766076365285,
            -0.9749039605455105,
            0,
            196.04988419676994,
            -111.50120232812357,
            -23.861396551224143,
            1,
        ]

        self.transform = np.array(values).reshape(
            (4, 4), order="F"
        )
        self.inverse_transform = np.linalg.inv(self.transform)

        self.tracking_valid = False
        self.visible = False

        self.create_timer(0.1, self.publish_candidates)

        self.get_logger().info(
            "Experimental registration candidates ready."
        )

    def tracking_callback(self, msg):
        self.tracking_valid = msg.data

        if not self.tracking_valid and self.visible:
            self.publish_candidates(delete=True)
            self.visible = False

    def make_marker(self, marker_id, transform, color, action):
        marker = Marker()
        marker.header.frame_id = "fp8000_femur_tracker_frame"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "registration_candidates"
        marker.id = marker_id
        marker.type = Marker.MESH_RESOURCE
        marker.action = action
        marker.mesh_resource = self.mesh_path

        marker.scale.x = 0.001
        marker.scale.y = 0.001
        marker.scale.z = 0.001

        # Translation: millimeters -> meters.
        marker.pose.position.x = float(transform[0, 3] / 1000)
        marker.pose.position.y = float(transform[1, 3] / 1000)
        marker.pose.position.z = float(transform[2, 3] / 1000)

        # Convert the rotation matrix to a ROS quaternion.
        from scipy.spatial.transform import Rotation
        q = Rotation.from_matrix(transform[:3, :3]).as_quat()

        marker.pose.orientation.x = float(q[0])
        marker.pose.orientation.y = float(q[1])
        marker.pose.orientation.z = float(q[2])
        marker.pose.orientation.w = float(q[3])

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 0.65

        return marker

    def publish_candidates(self, delete=False):
        if not self.tracking_valid and not delete:
            return

        action = Marker.DELETE if delete else Marker.ADD

        candidates = [
            (0, self.transform, (0.1, 0.3, 1.0)),
            (1, self.inverse_transform, (1.0, 0.5, 0.1)),
        ]

        for marker_id, transform, color in candidates:
            marker = self.make_marker(
                marker_id, transform, color, action
            )
            self.publisher.publish(marker)

        if not delete:
            self.visible = True


def main(args=None):
    rclpy.init(args=args)
    node = RegistrationTestNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.visible:
            node.publish_candidates(delete=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
