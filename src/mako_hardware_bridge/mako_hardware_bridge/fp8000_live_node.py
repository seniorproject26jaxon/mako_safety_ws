
"""Live FP8000 pose-log bridge for prototype ROS 2 visualization.

Reads the active Windows GLC pose_log.txt through WSL.
Not a validated real-time surgical interface.
"""

import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from mako_hardware_bridge.fp8000_log_parser import (
    FEMUR_ID,
    PROBE_ID,
    fp8000_quaternion,
    parse_pose_line,
    validate_rotation,
)


class FP8000LiveNode(Node):
    def __init__(self):
        super().__init__('fp8000_live_node')

        self.declare_parameter('log_path', '')
        self.declare_parameter('quality_threshold', 0.9)
        self.declare_parameter('tracking_timeout_sec', 0.25)

        self.path = self.get_parameter('log_path').value
        self.threshold = float(
            self.get_parameter('quality_threshold').value
        )
        self.timeout = float(
            self.get_parameter('tracking_timeout_sec').value
        )

        if not self.path:
            raise ValueError('Set the log_path ROS parameter.')

        self.tf = TransformBroadcaster(self)

        self.pose_pub = {
            PROBE_ID: self.create_publisher(
                PoseStamped, '/fp8000/live/probe_tracker_pose', 10
            ),
            FEMUR_ID: self.create_publisher(
                PoseStamped, '/fp8000/live/femur_tracker_pose', 10
            ),
        }

        self.valid_pub = {
            PROBE_ID: self.create_publisher(
                Bool, '/fp8000/live/probe_tracking_valid', 10
            ),
            FEMUR_ID: self.create_publisher(
                Bool, '/fp8000/live/femur_tracking_valid', 10
            ),
        }

        self.tip_pub = self.create_publisher(
            PoseStamped, '/fp8000/live/probe_tip_pose', 10
        )
        self.marker_pub = self.create_publisher(
            Marker, '/fp8000/live/probe_tip_marker', 10
        )

        self.last_valid = {PROBE_ID: 0.0, FEMUR_ID: 0.0}
        self.tracked = {PROBE_ID: False, FEMUR_ID: False}

        self.stream = None
        self.file_id = None
        self.pending = b''
        self.last_warning = 0.0

        self.timer = self.create_timer(0.03, self.poll)

        self.get_logger().info(
            'Following live FP8000 log (no recorded playback).'
        )

    def open_stream(self):
        try:
            stat = os.stat(self.path)
            identity = (stat.st_dev, stat.st_ino)

            if (
                self.stream is not None
                and self.file_id == identity
                and stat.st_size >= self.stream.tell()
            ):
                return True

            if self.stream is not None:
                self.stream.close()

            self.stream = open(self.path, 'rb', buffering=0)

            # Start at the newest records, not old recordings.
            self.stream.seek(0, os.SEEK_END)

            self.file_id = identity
            self.pending = b''

            self.get_logger().info(
                'Connected to active pose log at current end of file.'
            )
            return True

        except OSError as exc:
            if time.monotonic() - self.last_warning > 5.0:
                self.get_logger().warning(
                    f'Waiting for live pose log: {exc}'
                )
                self.last_warning = time.monotonic()
            return False

    def poll(self):
        if not self.open_stream():
            self.check_timeouts()
            return

        newest = {}

        try:
            # Read new data in bounded chunks.
            for _ in range(16):
                chunk = self.stream.read(65536)

                if not chunk:
                    break

                self.pending += chunk
                parts = self.pending.split(b'\n')
                self.pending = parts.pop()

                for raw in parts:
                    fields = raw.split()

                    if len(fields) < 6:
                        continue

                    try:
                        tool_id = int(fields[3])
                        quality = float(fields[5])
                    except ValueError:
                        continue

                    if tool_id not in (PROBE_ID, FEMUR_ID):
                        continue

                    if quality < self.threshold:
                        newest[tool_id] = None
                        continue

                    pose = parse_pose_line(
                        raw.decode('ascii', errors='replace')
                    )

                    if pose is not None and validate_rotation(pose):
                        newest[tool_id] = pose
                    else:
                        newest[tool_id] = None

            for tool_id, pose in newest.items():
                if pose is not None:
                    self.last_valid[tool_id] = time.monotonic()
                    self.publish_pose(tool_id, pose)
                else:
                    self.set_tracking(tool_id, False)

        except OSError as exc:
            self.get_logger().warning(f'Live log read error: {exc}')

            if self.stream is not None:
                self.stream.close()

            self.stream = None

        self.check_timeouts()

    def set_tracking(self, tool_id, valid):
        if self.tracked[tool_id] != valid:
            self.tracked[tool_id] = valid

            name = 'Probe' if tool_id == PROBE_ID else 'Femur'
            status = 'VALID' if valid else 'LOST'

            self.get_logger().info(f'{name} tracking {status}')

            if tool_id == PROBE_ID and not valid:
                marker = Marker()
                marker.header.frame_id = 'fp8000_camera_frame'
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = 'fp8000_live_probe_tip'
                marker.id = 0
                marker.action = Marker.DELETE
                self.marker_pub.publish(marker)

        self.valid_pub[tool_id].publish(Bool(data=valid))

    def check_timeouts(self):
        now = time.monotonic()

        for tool_id in (PROBE_ID, FEMUR_ID):
            if now - self.last_valid[tool_id] > self.timeout:
                self.set_tracking(tool_id, False)

    def publish_pose(self, tool_id, pose):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'fp8000_camera_frame'

        x, y, z = pose['translation_mm']

        msg.pose.position.x = x / 1000.0
        msg.pose.position.y = y / 1000.0
        msg.pose.position.z = z / 1000.0

        qx, qy, qz, qw = fp8000_quaternion(pose)

        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        self.pose_pub[tool_id].publish(msg)

        transform = TransformStamped()
        transform.header = msg.header

        transform.child_frame_id = (
            'fp8000_probe_tracker_frame'
            if tool_id == PROBE_ID
            else 'fp8000_femur_tracker_frame'
        )

        transform.transform.translation.x = msg.pose.position.x
        transform.transform.translation.y = msg.pose.position.y
        transform.transform.translation.z = msg.pose.position.z
        transform.transform.rotation = msg.pose.orientation

        self.tf.sendTransform(transform)
        self.set_tracking(tool_id, True)

        if tool_id == PROBE_ID:
            tip = PoseStamped()
            tip.header = msg.header

            tip.pose.position.x = pose['tip_mm'][0] / 1000.0
            tip.pose.position.y = pose['tip_mm'][1] / 1000.0
            tip.pose.position.z = pose['tip_mm'][2] / 1000.0
            tip.pose.orientation.w = 1.0

            self.tip_pub.publish(tip)

            marker = Marker()
            marker.header = tip.header
            marker.ns = 'fp8000_live_probe_tip'
            marker.id = 0
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = tip.pose

            marker.scale.x = 0.008
            marker.scale.y = 0.008
            marker.scale.z = 0.008

            marker.color.r = 1.0
            marker.color.g = 1.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            marker.lifetime.nanosec = 300000000
            self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = FP8000LiveNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.stream is not None:
                node.stream.close()
            node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
