import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from mako_safety_msgs.msg import RiskScore

class MakoVizNode(Node):
    def __init__(self):
        super().__init__('mako_viz_node')
        self.publisher = self.create_publisher(MarkerArray, '/safety/markers', 10)
        self.subscription = self.create_subscription(
            RiskScore,
            '/safety/risk_score',
            self.risk_callback,
            10
        )
        self.current_state = 'NORMAL'
        self.timer = self.create_timer(0.1, self.publish_markers)

    def risk_callback(self, msg):
        self.current_state = msg.safety_state

    def publish_markers(self):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'safety_boundary'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.5
        marker.pose.orientation.w = 1.0
        
        marker.scale.x = 0.50  # Matches 0.25m radius boundary
        marker.scale.y = 0.50
        marker.scale.z = 0.50
        
        marker.color.a = 0.4  # Transparency
        
        # Color coding per state
        if self.current_state == 'HALT':
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0  # Red
        elif self.current_state == 'WARNING':
            marker.color.r = 1.0
            marker.color.g = 1.0
            marker.color.b = 0.0  # Yellow
        else:
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0  # Green

        marker_array.markers.append(marker)
        self.publisher.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = MakoVizNode()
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
