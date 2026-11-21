
import os

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from std_msgs.msg import Bool
from ament_index_python.packages import get_package_share_directory


class FP8000LiveFemurNode(Node):
    def __init__(self):
        super().__init__("fp8000_live_femur_node")

        self.marker_pub = self.create_publisher(
            Marker, "/fp8000/live/femur_mesh_marker", 10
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

        self.tracking_valid = False
        self.marker_visible = False

        self.timer = self.create_timer(0.1, self.publish_marker)

        self.get_logger().info(
            "Live femur visualization initialized. "
            "Waiting for physical femur tracking."
        )

    def tracking_callback(self, msg):
        self.tracking_valid = msg.data

        if not self.tracking_valid and self.marker_visible:
            self.publish_delete()
            self.marker_visible = False

    def create_marker(self, action):
        marker = Marker()

        marker.header.frame_id = "fp8000_femur_tracker_frame"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = "live_femur_mesh"
        marker.id = 0
        marker.type = Marker.MESH_RESOURCE
        marker.action = action

        marker.mesh_resource = self.mesh_path

        marker.scale.x = 0.001
        marker.scale.y = 0.001
        marker.scale.z = 0.001

        # Existing visualization-centering correction.
        # NOT a validated tracker-to-bone registration.
        marker.pose.position.x = -0.126384
        marker.pose.position.y = -0.001892
        marker.pose.position.z = 0.135419
        marker.pose.orientation.w = 1.0

        marker.color.r = 0.0
        marker.color.g = 0.8
        marker.color.b = 0.2
        marker.color.a = 0.95

        return marker

    def publish_marker(self):
        if not self.tracking_valid:
            return

        marker = self.create_marker(Marker.ADD)
        self.marker_pub.publish(marker)
        self.marker_visible = True

    def publish_delete(self):
        marker = self.create_marker(Marker.DELETE)
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = FP8000LiveFemurNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.marker_visible:
            node.publish_delete()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
