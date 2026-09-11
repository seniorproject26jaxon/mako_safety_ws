import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import math

class MockPosePublisher(Node):
    def __init__(self):
        super().__init__('mock_pose_publisher')
        
        # Publish to /perception/tool_pose at 30 Hz
        self.publisher_ = self.create_publisher(PoseStamped, '/perception/tool_pose', 10)
        self.timer = self.create_timer(0.033, self.publish_pose)
        
        # Target trajectory baseline (x=0.5, y=0.2)
        self.base_x = 0.5
        self.base_y = 0.2
        self.time_counter = 0.0

        self.get_logger().info('Mock Tool Pose Publisher started. Simulating trajectory drift...')

    def publish_pose(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mako_base'

        # Simulate expanding circular drift away from the target
        drift_radius_m = (math.sin(self.time_counter * 0.5) + 1.0) * 0.0015  # Ranges 0.0mm to 3.0mm drift
        
        msg.pose.position.x = self.base_x + drift_radius_m * math.cos(self.time_counter)
        msg.pose.position.y = self.base_y + drift_radius_m * math.sin(self.time_counter)
        msg.pose.position.z = 0.1  # Fixed height

        self.publisher_.publish(msg)
        self.time_counter += 0.05

def main(args=None):
    rclpy.init(args=args)
    node = MockPosePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
