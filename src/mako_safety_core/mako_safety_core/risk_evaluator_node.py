import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mako_safety_msgs.msg import RiskScore
import math

class RiskEvaluatorNode(Node):
    def __init__(self):
        super().__init__('risk_evaluator_node')
        
        # Subscribe to simulated/real tool pose
        self.subscription = self.create_subscription(
            PoseStamped, 
            '/perception/tool_pose', 
            self.pose_callback, 
            10
        )
        
        # Publisher for safety risk score R(t)
        self.publisher_ = self.create_publisher(RiskScore, '/safety/risk_score', 10)
        
        # Simulated target center (acetabulum phantom origin)
        self.target_x = 0.5
        self.target_y = 0.2

        self.get_logger().info('Mako Safety Core Risk Evaluator initialized.')

    def pose_callback(self, msg):
        # Calculate spatial deviation from target trajectory
        dx = msg.pose.position.x - self.target_x
        dy = msg.pose.position.y - self.target_y
        deviation_mm = math.sqrt(dx**2 + dy**2) * 1000.0  # Convert to mm

        # Calculate normalized risk scalar R(t) (Threshold: 2.0mm deviation = R(t) of 1.0)
        risk_scalar = deviation_mm / 2.0

        risk_msg = RiskScore()
        risk_msg.header.stamp = self.get_clock().now().to_msg()
        risk_msg.header.frame_id = 'mako_base'
        risk_msg.deviation_mm = deviation_mm
        risk_msg.risk_scalar = risk_scalar

        # State machine bounds
        if risk_scalar < 0.3:
            risk_msg.safety_state = "NOMINAL"
        elif 0.3 <= risk_scalar < 0.7:
            risk_msg.safety_state = "WARNING"
        else:
            risk_msg.safety_state = "HALT"

        self.publisher_.publish(risk_msg)
        self.get_logger().info(f'State: {risk_msg.safety_state} | Dev: {deviation_mm:.2f}mm | R(t): {risk_scalar:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = RiskEvaluatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
