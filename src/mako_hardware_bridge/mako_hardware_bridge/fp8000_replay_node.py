"""ROS 2 node for replaying recorded FP8000 optical tracking data."""

import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TransformStamped
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster

from mako_hardware_bridge.fp8000_log_parser import (
    PROBE_ID,
    FEMUR_ID,
    parse_pose_line,
    validate_rotation,
    fp8000_quaternion,
)


class FP8000ReplayNode(Node):
    def __init__(self):
        super().__init__('fp8000_replay_node')

        self.tf_broadcaster = TransformBroadcaster(self)

        self.declare_parameter('log_path', '')
        self.declare_parameter('start_timestamp', 750127.242685)
        self.declare_parameter('end_timestamp', 750129.920716)

        log_path = self.get_parameter('log_path').value
        start_time = self.get_parameter('start_timestamp').value
        end_time = self.get_parameter('end_timestamp').value

        if log_path:
            self.recorded_pairs = self.load_recorded_poses(
                log_path, start_time, end_time
            )

            self.get_logger().info(
                f'Loaded {len(self.recorded_pairs)} '
                'synchronized FP8000 pose pairs.'
            )
        else:
            self.recorded_pairs = []
            self.get_logger().warning(
                'No FP8000 log path configured.'
            )

        self.get_logger().info(
            'FP8000 recorded-data replay node initialized.'
        )

        self.probe_publisher = self.create_publisher(
            PoseStamped,
            '/fp8000/replay/probe_tip_pose',
            10
        )

        self.probe_tip_marker_publisher = self.create_publisher(
            Marker, '/fp8000/replay/probe_tip_marker', 10
        )

        self.probe_tracker_publisher = self.create_publisher(
            PoseStamped, '/fp8000/replay/probe_tracker_pose', 10
        )

        self.femur_publisher = self.create_publisher(
            PoseStamped,
            '/fp8000/replay/femur_tracker_pose',
            10
        )

        self.playback_index = 0
        self.playback_start_time = None
        self.playback_finished = False

        if self.recorded_pairs:
            self.timer = self.create_timer(
                0.002,
                self.advance_playback
            )

    def load_recorded_poses(self, log_path, start_time, end_time):
        """Load synchronized, quality-1 FP8000 pose pairs."""

        poses_by_timestamp = {}

        with open(log_path, encoding='utf-8', errors='replace') as log:
            next(log)

            for line in log:
                pose = parse_pose_line(line)

                if pose is None:
                    continue

                timestamp = pose['timestamp']

                if not start_time <= timestamp <= end_time:
                    continue

                if not validate_rotation(pose):
                    continue

                poses_by_timestamp.setdefault(timestamp, {})[
                    pose['tool_id']
                ] = pose

        synchronized_pairs = []

        for timestamp in sorted(poses_by_timestamp):
            poses = poses_by_timestamp[timestamp]

            if PROBE_ID in poses and FEMUR_ID in poses:
                synchronized_pairs.append((
                    timestamp,
                    poses[PROBE_ID],
                    poses[FEMUR_ID],
                ))

        return synchronized_pairs

    def advance_playback(self):
        """Advance recorded FP8000 poses using their relative timestamps."""

        if self.playback_finished:
            return

        if self.playback_start_time is None:
            self.playback_start_time = time.monotonic()

        elapsed = time.monotonic() - self.playback_start_time
        first_timestamp = self.recorded_pairs[0][0]

        while self.playback_index < len(self.recorded_pairs):
            timestamp, probe, femur = self.recorded_pairs[
                self.playback_index
            ]

            if timestamp - first_timestamp > elapsed:
                break

            self.publish_probe_tip(probe)
            self.publish_probe_tip_marker(probe)
            self.publish_probe_tracker(probe)
            self.publish_femur_tracker(femur)

            self.playback_index += 1

            if self.playback_index % 250 == 0:
                self.get_logger().info(
                    f'Playback: {self.playback_index}/'
                    f'{len(self.recorded_pairs)} synchronized pairs'
                )

        if self.playback_index >= len(self.recorded_pairs):
            self.playback_index = 0
            self.playback_start_time = None

            self.get_logger().info(
                'Recorded FP8000 playback loop restarting.'
        )

    def publish_probe_tip(self, probe):
        """Publish the recorded probe-tip position in meters."""

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'fp8000_camera_frame'

        x, y, z = probe['tip_mm']

        pose.pose.position.x = x / 1000.0
        pose.pose.position.y = y / 1000.0
        pose.pose.position.z = z / 1000.0

        # Identity orientation: tip position only.
        # This is NOT the measured probe orientation.
        pose.pose.orientation.w = 1.0

        self.probe_publisher.publish(pose)

    def publish_probe_tip_marker(self, probe):
        """Visualize the recorded FP8000 probe tip as a yellow sphere."""

        marker = Marker()

        marker.header.frame_id = 'fp8000_camera_frame'
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'fp8000_recorded_probe_tip'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        # Convert recorded millimeters to ROS meters.
        marker.pose.position.x = probe['tip_mm'][0] / 1000.0
        marker.pose.position.y = probe['tip_mm'][1] / 1000.0
        marker.pose.position.z = probe['tip_mm'][2] / 1000.0
        marker.pose.orientation.w = 1.0

        # Sphere diameter: 8 mm.
        marker.scale.x = 0.008
        marker.scale.y = 0.008
        marker.scale.z = 0.008

        # Yellow, fully opaque.
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        self.probe_tip_marker_publisher.publish(marker)

    def publish_femur_tracker(self, femur):
        """Publish the recorded femur tracker position in meters."""

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'fp8000_camera_frame'

        x, y, z = femur['translation_mm']

        pose.pose.position.x = x / 1000.0
        pose.pose.position.y = y / 1000.0
        pose.pose.position.z = z / 1000.0

        # Measured femur tracker orientation in the FP8000 camera frame.
        qx, qy, qz, qw = fp8000_quaternion(femur)

        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        self.femur_publisher.publish(pose)

        self.broadcast_tracker_transform(
            pose, 'fp8000_femur_tracker_frame'
        )

    def publish_probe_tracker(self, probe):
        """Publish the recorded probe tracker 6-DoF pose."""

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'fp8000_camera_frame'

        x, y, z = probe['translation_mm']

        pose.pose.position.x = x / 1000.0
        pose.pose.position.y = y / 1000.0
        pose.pose.position.z = z / 1000.0

        qx, qy, qz, qw = fp8000_quaternion(probe)

        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        self.probe_tracker_publisher.publish(pose)

        self.broadcast_tracker_transform(
            pose, 'fp8000_probe_tracker_frame'
        )

    def broadcast_tracker_transform(self, pose, child_frame_id):
        """Broadcast a recorded tracker pose as a ROS TF transform."""

        transform = TransformStamped()

        transform.header = pose.header
        transform.child_frame_id = child_frame_id

        transform.transform.translation.x = pose.pose.position.x
        transform.transform.translation.y = pose.pose.position.y
        transform.transform.translation.z = pose.pose.position.z

        transform.transform.rotation = pose.pose.orientation

        self.tf_broadcaster.sendTransform(transform)



def main(args=None):
    rclpy.init(args=args)
    node = FP8000ReplayNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()