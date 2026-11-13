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
        self.bone_qx = 0.0
        self.bone_qy = 0.0
        self.bone_qz = 0.0
        self.bone_qw = 1.0
        # Simulated surgical pointer pose
        self.pointer_x = 0.1
        self.pointer_y = 0.0
        self.pointer_z = 0.05

        self.pointer_qx = 0.0
        self.pointer_qy = 0.0
        self.pointer_qz = 0.0
        self.pointer_qw = 1.0
        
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
        t.transform.rotation.x = self.bone_qx
        t.transform.rotation.y = self.bone_qy
        t.transform.rotation.z = self.bone_qz
        t.transform.rotation.w = self.bone_qw
        self.tf_broadcaster.sendTransform(t)
        pointer_tf = TransformStamped()
        pointer_tf.header.stamp = self.get_clock().now().to_msg()
        pointer_tf.header.frame_id = 'camera_frame'
        pointer_tf.child_frame_id = 'surgical_pointer_frame'

        pointer_tf.transform.translation.x = self.pointer_x
        pointer_tf.transform.translation.y = self.pointer_y
        pointer_tf.transform.translation.z = self.pointer_z

        pointer_tf.transform.rotation.x = self.pointer_qx
        pointer_tf.transform.rotation.y = self.pointer_qy
        pointer_tf.transform.rotation.z = self.pointer_qz
        pointer_tf.transform.rotation.w = self.pointer_qw

        self.tf_broadcaster.sendTransform(pointer_tf)

    def add_6dof_controls(self, interactive_marker):
        axes = {
            "x": (1.0, 1.0, 0.0, 0.0),
            "y": (1.0, 0.0, 0.0, 1.0),
            "z": (1.0, 0.0, 1.0, 0.0),
        }

        for axis, (w, x, y, z) in axes.items():
            for mode_name, mode in (
                ("rotate", InteractiveMarkerControl.ROTATE_AXIS),
                ("move", InteractiveMarkerControl.MOVE_AXIS),
            ):
                control = InteractiveMarkerControl()
                control.name = f"{mode_name}_{axis}"
                control.orientation.w = w
                control.orientation.x = x
                control.orientation.y = y
                control.orientation.z = z
                control.orientation_mode = InteractiveMarkerControl.FIXED
                control.interaction_mode = mode
                interactive_marker.controls.append(control)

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
        bone_control.interaction_mode = InteractiveMarkerControl.NONE

        mesh_visual = Marker()
        mesh_visual.type = Marker.MESH_RESOURCE
        mesh_visual.mesh_resource = self.mesh_path
        mesh_visual.scale.x = 0.001
        mesh_visual.scale.y = 0.001
        mesh_visual.scale.z = 0.001
        # Center the femur mesh around the interactive marker's origin.
        # Offsets account for the 0.001 mesh scale.
        mesh_visual.pose.position.x = -0.126384
        mesh_visual.pose.position.y = -0.001892
        mesh_visual.pose.position.z = 0.135419
        mesh_visual.pose.orientation.w = 1.0
        mesh_visual.color.r = 0.0
        mesh_visual.color.g = 0.8
        mesh_visual.color.b = 0.2
        mesh_visual.color.a = 1.0

        bone_control.markers.append(mesh_visual)
        bone_marker.controls.append(bone_control)

        self.add_6dof_controls(bone_marker)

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
        p_control.interaction_mode = InteractiveMarkerControl.NONE
        p_control.markers.append(pointer_shaft)
        p_control.markers.append(pointer_tip)
        pointer_int_marker.controls.append(p_control)

        self.add_6dof_controls(pointer_int_marker)

        self.server.insert(
            pointer_int_marker,
            feedback_callback=self.pointer_feedback
        )
        self.server.applyChanges()

    def bone_feedback(self, feedback):
        if feedback.event_type == feedback.POSE_UPDATE:
            self.bone_x = feedback.pose.position.x
            self.bone_y = feedback.pose.position.y
            self.bone_z = feedback.pose.position.z
            self.bone_qx = feedback.pose.orientation.x
            self.bone_qy = feedback.pose.orientation.y
            self.bone_qz = feedback.pose.orientation.z
            self.bone_qw = feedback.pose.orientation.w

    def pointer_feedback(self, feedback):
        if feedback.event_type == feedback.POSE_UPDATE:
            self.pointer_x = feedback.pose.position.x
            self.pointer_y = feedback.pose.position.y
            self.pointer_z = feedback.pose.position.z

            self.pointer_qx = feedback.pose.orientation.x
            self.pointer_qy = feedback.pose.orientation.y
            self.pointer_qz = feedback.pose.orientation.z
            self.pointer_qw = feedback.pose.orientation.w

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
