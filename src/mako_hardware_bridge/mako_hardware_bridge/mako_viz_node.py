import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from mako_safety_msgs.msg import RiskScore
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class MakoVizNode(Node):
    def __init__(self):
        super().__init__('mako_viz_node')
        
        # TF2 Listener setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscriptions & Publishers
        self.risk_sub = self.create_subscription(
            RiskScore, '/safety/risk_score', self.risk_callback, 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/safety/markers', 10)
        
        self.current_state = 'NORMAL'
        self.timer = self.create_timer(0.1, self.publish_markers)  # 10 Hz update loop

    def risk_callback(self, msg):
        self.current_state = msg.safety_state

    def publish_markers(self):
        # Dynamically look up position of mako_tool_tip frame relative to base_link
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link',
                'mako_tool_tip',
                rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            z = t.transform.translation.z
        except TransformException:
            # Frame transform not available yet
            return

        marker_array = MarkerArray()
        
        # Dynamic Safety Boundary Sphere
        sphere = Marker()
        sphere.header.frame_id = 'base_link'
        sphere.header.stamp = self.get_clock().now().to_msg()
        sphere.ns = 'safety_boundary'
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = x
        sphere.pose.position.y = y
        sphere.pose.position.z = z
        sphere.scale.x = 0.25
        sphere.scale.y = 0.25
        sphere.scale.z = 0.25
        
        if self.current_state == 'HALT':
            sphere.color.r = 1.0
            sphere.color.g = 0.0
            sphere.color.b = 0.0
            sphere.color.a = 0.6
        else:
            sphere.color.r = 0.0
            sphere.color.g = 1.0
            sphere.color.b = 0.0
            sphere.color.a = 0.4

        marker_array.markers.append(sphere)
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = MakoVizNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
