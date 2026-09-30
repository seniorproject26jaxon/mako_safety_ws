import math
import rclpy
from rclpy.node import Node
from mako_safety_msgs.msg import RiskScore
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class MakoSafetyCore(Node):
    def __init__(self):
        super().__init__('mako_safety_core')

        # Thresholds
        self.MAX_SAFE_RADIUS = 0.65  # meters

        # TF Listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publisher
        self.risk_pub = self.create_publisher(RiskScore, '/safety/risk_score', 10)

        # Check boundary at 20 Hz (50 ms loop)
        self.timer = self.create_timer(0.05, self.evaluate_spatial_boundary)
        self.get_logger().info("Mako Safety Core initialized. Monitoring spatial boundaries...")

    def evaluate_spatial_boundary(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'mako_tool_tip',
                rclpy.time.Time())

            x = t.transform.translation.x
            y = t.transform.translation.y
            z = t.transform.translation.z

            # Calculate Euclidean distance from base
            distance = math.sqrt(x**2 + y**2 + z**2)

            msg = RiskScore()
            msg.header.stamp = self.get_clock().now().to_msg()

            if distance > self.MAX_SAFE_RADIUS:
                msg.safety_state = 'HALT'
                msg.risk_score = 1.0
                self.get_logger().warn(
                    f"SAFETY BREACH! Distance: {distance:.3f}m > Max: {self.MAX_SAFE_RADIUS}m", 
                    throttle_duration_sec=1.0)
            else:
                msg.safety_state = 'NORMAL'
                msg.risk_score = distance / self.MAX_SAFE_RADIUS

            self.risk_pub.publish(msg)

        except TransformException:
            # TF not ready yet
            pass

def main(args=None):
    rclpy.init(args=args)
    node = MakoSafetyCore()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
