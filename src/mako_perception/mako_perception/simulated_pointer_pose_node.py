
import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener, TransformException


class SimulatedPointerPoseNode(Node):
    def __init__(self):
        super().__init__('simulated_pointer_pose_node')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publisher = self.create_publisher(
            PoseStamped, '/perception/tool_pose', 10
        )

        self.timer = self.create_timer(0.1, self.publish_pose)

        self.get_logger().info(
            'Simulated pointer pose adapter initialized.'
        )

    def publish_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'camera_frame',
                'surgical_pointer_frame',
                Time(),
            )
        except TransformException:
            return

        pose = PoseStamped()
        pose.header.frame_id = 'camera_frame'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation

        self.publisher.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedPointerPoseNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
