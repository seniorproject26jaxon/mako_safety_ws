#!/usr/init/env python3
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from ament_index_python.packages import get_package_share_directory

class FemurTfPublisher(Node):
    def __init__(self):
        super().__init__('femur_tf_publisher')
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.marker_pub = self.create_publisher(MarkerArray, '/safety/markers', 10)
        
        self.timer = self.create_timer(0.1, self.broadcast_transform)
        
        package_share_dir = get_package_share_directory('mako_hardware_bridge')
        self.mesh_path = f"file://{os.path.join(package_share_dir, 'meshes', 'femur.ply')}"
        self.get_logger().info(f"Loading mesh from: {self.mesh_path}")
        
    def broadcast_transform(self):
        # 1. Broadcast TF Transform
        t = TransformStamped()
        t.header.stamp.sec = 0
        t.header.stamp.nanosec = 0
        t.header.frame_id = 'camera_frame'
        t.child_frame_id = 'femur_bone_frame'
        t.transform.translation.z = 0.5
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)
        
        marker_array = MarkerArray()
        
        # Note: Adjust these offsets if your femur mesh is at a different coordinate location
        # (e.g., if the mesh center is at y = -0.1, z = -0.1 relative to the frame origin)
        femur_offset_x = 0.0
        femur_offset_y = 0.0
        femur_offset_z = -0.15
        
        # 2. Femur Mesh Marker (Nominal Green Core)
        mesh_marker = Marker()
        mesh_marker.header.stamp.sec = 0
        mesh_marker.header.stamp.nanosec = 0
        mesh_marker.header.frame_id = 'femur_bone_frame'
        mesh_marker.ns = 'femur_mesh'
        mesh_marker.id = 0
        mesh_marker.type = Marker.MESH_RESOURCE
        mesh_marker.action = Marker.ADD
        mesh_marker.mesh_resource = self.mesh_path
        mesh_marker.scale.x = 0.001
        mesh_marker.scale.y = 0.001
        mesh_marker.scale.z = 0.001
        # Position the mesh
        mesh_marker.pose.position.x = femur_offset_x
        mesh_marker.pose.position.y = femur_offset_y
        mesh_marker.pose.position.z = femur_offset_z
        mesh_marker.pose.orientation.w = 1.0
        # Green color for nominal bone core
        mesh_marker.color.r = 0.0
        mesh_marker.color.g = 1.0
        mesh_marker.color.b = 0.0
        mesh_marker.color.a = 0.9  # Mostly opaque green femur
        marker_array.markers.append(mesh_marker)
        
        # 3. Yellow Zone - Warning Flanks (Enveloping the bone)
        yellow_marker = Marker()
        yellow_marker.header.stamp.sec = 0
        yellow_marker.header.stamp.nanosec = 0
        yellow_marker.header.frame_id = 'femur_bone_frame'
        yellow_marker.ns = 'safety_zones'
        yellow_marker.id = 1
        yellow_marker.type = Marker.CUBE
        yellow_marker.action = Marker.ADD
        yellow_marker.pose.position.x = femur_offset_x
        yellow_marker.pose.position.y = femur_offset_y
        yellow_marker.pose.position.z = femur_offset_z
        yellow_marker.scale.x = 0.04
        yellow_marker.scale.y = 0.04
        yellow_marker.scale.z = 0.08
        yellow_marker.color.r = 1.0
        yellow_marker.color.g = 1.0
        yellow_marker.color.b = 0.0
        yellow_marker.color.a = 0.4  # Semi-transparent yellow warning shell
        marker_array.markers.append(yellow_marker)
        
        # 4. Red Zone - Halt (Outer Perimeter Shell)
        red_marker = Marker()
        red_marker.header.stamp.sec = 0
        red_marker.header.stamp.nanosec = 0
        red_marker.header.frame_id = 'femur_bone_frame'
        red_marker.ns = 'safety_zones'
        red_marker.id = 2
        red_marker.type = Marker.CUBE
        red_marker.action = Marker.ADD
        red_marker.pose.position.x = femur_offset_x
        red_marker.pose.position.y = femur_offset_y
        red_marker.pose.position.z = femur_offset_z
        red_marker.scale.x = 0.07
        red_marker.scale.y = 0.07
        red_marker.scale.z = 0.12
        red_marker.color.r = 1.0
        red_marker.color.g = 0.0
        red_marker.color.b = 0.0
        red_marker.color.a = 0.25  # Outer red halt boundary shell
        marker_array.markers.append(red_marker)
        
        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = FemurTfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()
