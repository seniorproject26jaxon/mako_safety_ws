import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
import tf2_ros
from tf2_ros import TransformException

class MakoDriftNode(Node):
    def __init__(self):
        super().__init__('mako_drift_node')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        
        self.timer = self.create_timer(0.05, self.inject_drift)
        self.start_time = self.get_clock().now()
        self.get_logger().info("MakoDriftNode active: Applying real-time drift injection.")

    def inject_drift(self):
        try:
            # Look up transform from base_link to link_2
            if not self.tf_buffer.can_transform('base_link', 'link_2', rclpy.time.Time()):
                return

            t_base = self.tf_buffer.lookup_transform('base_link', 'link_2', rclpy.time.Time())
            
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
            drift_offset = 0.04 * math.sin(elapsed * 1.0)  # ±4cm sensor drift wave

            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'link_2'
            t.child_frame_id = 'mako_tool_tip'

            # Apply drift along X while maintaining the 0.35m tool offset
            t.transform.translation.x = 0.0 + drift_offset
            t.transform.translation.y = 0.0
            t.transform.translation.z = 0.35
            
            t.transform.rotation.x = 0.0
            t.transform.rotation.y = 0.0
            t.transform.rotation.z = 0.0
            t.transform.rotation.w = 1.0

            self.tf_broadcaster.sendTransform(t)

        except TransformException as ex:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = MakoDriftNode()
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
