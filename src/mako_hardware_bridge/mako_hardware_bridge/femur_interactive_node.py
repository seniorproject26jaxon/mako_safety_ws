#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Point
import tf2_ros
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker
from ament_index_python.packages import get_package_share_directory

class FemurInteractiveNode(Node):
    def __init__(self):
        super().__init__('femur_interactive_node')

        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.timer = self.create_timer(0.1, self.broadcast_transform)

        self.server = InteractiveMarkerServer(self, "femur_interactive_server")

        package_share_dir = get_package_share_directory('mako_hardware_bridge')
        self.mesh_path = f"file://{os.path.join(package_share_dir, 'meshes', 'femur.ply')}"

        self.bone_x, self.bone_y, self.bone_z = 0.0, 0.0, 0.0
        
        self.create_markers()
        self.get_logger().info("Femur interactive node with surgical pointer initialized successfully!")

    def broadcast_transform(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'camera_frame'
        t.child_frame_id = 'femur_bone_frame'
        t.transform.translation.x = self.bone_x
        t.transform.translation.y = self.bone_y
        t.transform.translation.z = self.bone_z
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def create_markers(self):
        # --- Marker 1: Draggable Femur Bone ---
        bone_marker = InteractiveMarker()
        bone_marker.header.frame_id = 'camera_frame'
        bone_marker.name = "draggable_femur_bone"
        bone_marker.description = "Drag Bone"
        bone_marker.pose.position.x = self.bone_x
        bone_marker.pose.position.y = self.bone_y
        bone_marker.pose.position.z = self.bone_z
        bone_marker.pose.orientation.w = 1.0

        bone_control = InteractiveMarkerControl()
        bone_control.always_visible = True

        mesh_visual = Marker()
        mesh_visual.type = Marker.MESH_RESOURCE
        mesh_visual.mesh_resource = self.mesh_path
        mesh_visual.scale.x = 0.001
        mesh_visual.scale.y = 0.001
        mesh_visual.scale.z = 0.001
        mesh_visual.color.r = 0.0
        mesh_visual.color.g = 0.8
        mesh_visual.color.b = 0.2
        mesh_visual.color.a = 1.0

        bone_control.markers.append(mesh_visual)
        bone_marker.controls.append(bone_control)

        # Add 6-DoF Move controls
        move_control = InteractiveMarkerControl()
        move_control.orientation.w = 1.0
        move_control.orientation.x = 1.0
        move_control.orientation.y = 0.0
        move_control.orientation.z = 0.0
        move_control.name = "move_3d"
        move_control.interaction_mode = InteractiveMarkerControl.MOVE_ROTATE_3D
        bone_marker.controls.append(move_control)

        self.server.insert(bone_marker, feedback_callback=self.bone_feedback)
        
        # --- Marker 2: Surgical Bone Pointer ---
        pointer_shaft = Marker()
        pointer_shaft.header.frame_id = 'camera_frame'
        pointer_shaft.header.stamp = self.get_clock().now().to_msg()
        pointer_shaft.ns = "surgical_pointer_shaft"
        pointer_shaft.id = 201
        pointer_shaft.type = Marker.CYLINDER
        pointer_shaft.action = Marker.ADD
        pointer_shaft.pose.position.x = 0.1
        pointer_shaft.pose.position.y = 0.0
        pointer_shaft.pose.position.z = 0.05
        pointer_shaft.pose.orientation.w = 1.0
        pointer_shaft.scale.x = 0.006
        pointer_shaft.scale.y = 0.006
        pointer_shaft.scale.z = 0.180
        pointer_shaft.color.r = 0.8
        pointer_shaft.color.g = 0.85
        pointer_shaft.color.b = 0.9
        pointer_shaft.color.a = 1.0

        pointer_tip = Marker()
        pointer_tip.header.frame_id = 'camera_frame'
        pointer_tip.header.stamp = self.get_clock().now().to_msg()
        pointer_tip.ns = "surgical_pointer_tip"
        pointer_tip.id = 202
        pointer_tip.type = Marker.SPHERE
        pointer_tip.action = Marker.ADD
        pointer_tip.pose.position.x = 0.1
        pointer_tip.pose.position.y = 0.0
        pointer_tip.pose.position.z = 0.140
        pointer_tip.pose.orientation.w = 1.0
        pointer_tip.scale.x = 0.004
        pointer_tip.scale.y = 0.004
        pointer_tip.scale.z = 0.004
        pointer_tip.color.r = 1.0
        pointer_tip.color.g = 0.84
        pointer_tip.color.b = 0.0
        pointer_tip.color.a = 1.0

        pointer_int_marker = InteractiveMarker()
        pointer_int_marker.header.frame_id = 'camera_frame'
        pointer_int_marker.name = "surgical_pointer"
        pointer_int_marker.description = "Surgical Pointer"
        pointer_int_marker.pose.position.x = 0.1
        pointer_int_marker.pose.position.y = 0.0
        pointer_int_marker.pose.position.z = 0.05
        pointer_int_marker.pose.orientation.w = 1.0

        p_control = InteractiveMarkerControl()
        p_control.always_visible = True
        p_control.markers.append(pointer_shaft)
        p_control.markers.append(pointer_tip)
        pointer_int_marker.controls.append(p_control)

        pointer_move_control = InteractiveMarkerControl()
        pointer_move_control.orientation.w = 1.0
        pointer_move_control.orientation.x = 1.0
        pointer_move_control.orientation.y = 0.0
        pointer_move_control.orientation.z = 0.0
        pointer_move_control.name = "move_pointer_3d"
        pointer_move_control.interaction_mode = InteractiveMarkerControl.MOVE_ROTATE_3D
        pointer_int_marker.controls.append(pointer_move_control)

        self.server.insert(pointer_int_marker)
        self.server.applyChanges()

    def bone_feedback(self, feedback):
        if feedback.event_type == feedback.POSE_UPDATE:
            self.bone_x = feedback.pose.position.x
            self.bone_y = feedback.pose.position.y
            self.bone_z = feedback.pose.position.z

def main(args=None):
    rclpy.init(args=args)
    node = FemurInteractiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
