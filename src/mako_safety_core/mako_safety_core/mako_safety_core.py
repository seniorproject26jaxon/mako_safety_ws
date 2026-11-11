import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from mako_safety_msgs.msg import RiskScore
from tf2_ros import TransformException, Buffer, TransformListener

class MakoSafetyCore(Node):
    def __init__(self):
        super().__init__('mako_safety_core')
        
        self.WARNING_RADIUS = 0.20
        self.HALT_RADIUS = 0.25
        self.current_state = 'NORMAL'
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.risk_pub = self.create_publisher(RiskScore, '/safety/risk_score', 10)
        self.timer = self.create_timer(0.1, self.evaluate_spatial_boundary)
        self.get_logger().info("MakoSafetyCore active with 3-state logic (NORMAL, WARNING, HALT).")

    def evaluate_spatial_boundary(self):
        try:
            if not self.tf_buffer.can_transform('base_link', 'mako_tool_tip', Time()):
                return

            t = self.tf_buffer.lookup_transform('base_link', 'mako_tool_tip', Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            
            distance_xy = math.sqrt(x**2 + y**2)
            
            # Three-state boundary logic
            if distance_xy >= self.HALT_RADIUS:
                self.current_state = 'HALT'
            elif distance_xy >= self.WARNING_RADIUS:
                self.current_state = 'WARNING'
            else:
                self.current_state = 'NORMAL'

            msg = RiskScore()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.safety_state = self.current_state
            msg.deviation_mm = (distance_xy - self.HALT_RADIUS) * 1000.0
            msg.velocity_mm_s = 0.0
            msg.risk_scalar = distance_xy / self.HALT_RADIUS
            
            self.risk_pub.publish(msg)
            self.get_logger().info(f"State: {self.current_state} | XY Radius: {distance_xy:.3f}m", throttle_duration_sec=1.0)

        except TransformException as ex:
            self.get_logger().error(f"TF Exception: {ex}", throttle_duration_sec=2.0)

def main(args=None):
    rclpy.init(args=args)
    node = MakoSafetyCore()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
