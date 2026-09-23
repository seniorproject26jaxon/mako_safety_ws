import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from mako_safety_msgs.msg import RiskScore

class MakoVizNode(Node):
    def __init__(self):
        super().__init__('mako_viz_node')
        
        self.sub_risk = self.create_subscription(RiskScore, '/safety/risk_score', self.risk_callback, 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/safety/markers', 10)
        self.pub_path = self.create_publisher(Path, '/safety/tool_path', 10)

        self.path = Path()
        self.path.header.frame_id = 'map'
        self.current_risk = RiskScore()
        self.current_risk.safety_state = 'NORMAL'
        
        self.timer = self.create_timer(0.1, self.publish_viz) # 10 Hz
        self.get_logger().info("MAKO RViz2 Visualization Node Started.")

    def risk_callback(self, msg):
        self.current_risk = msg

    def publish_viz(self):
        now = self.get_clock().now().to_msg()

        # 1. Update Simulated Tool Trajectory Pose
        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = 'map'
        pose.pose.position.x = 0.5
        pose.pose.position.y = 0.1
        pose.pose.position.z = 0.2

        self.path.header.stamp = now
        self.path.poses.append(pose)
        if len(self.path.poses) > 100:
            self.path.poses.pop(0)
        self.pub_path.publish(self.path)

        # 2. Dynamic Safety Boundary Marker (Sphere)
        sphere = Marker()
        sphere.header.frame_id = 'map'
        sphere.header.stamp = now
        sphere.ns = 'safety_envelope'
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position = pose.pose.position
        sphere.scale.x, sphere.scale.y, sphere.scale.z = 0.3, 0.3, 0.3

        if self.current_risk.safety_state == 'HALT':
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 1.0, 0.0, 0.0, 0.7  # Red
        elif self.current_risk.safety_state == 'WARNING':
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 1.0, 1.0, 0.0, 0.5  # Yellow
        else:
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 0.0, 1.0, 0.0, 0.3  # Green

        # 3. Spatial Drift Vector Marker (Arrow)
        arrow = Marker()
        arrow.header.frame_id = 'map'
        arrow.header.stamp = now
        arrow.ns = 'drift_vector'
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.points = [
            pose.pose.position, 
            Point(x=pose.pose.position.x + 0.12, y=pose.pose.position.y + 0.05, z=pose.pose.position.z)
        ]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.01, 0.02, 0.03
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.5, 0.0, 0.9  # Orange

        markers = MarkerArray()
        markers.markers = [sphere, arrow]
        self.pub_markers.publish(markers)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(MakoVizNode())
    rclpy.shutdown()

if __name__ == '__main__':
    main()
