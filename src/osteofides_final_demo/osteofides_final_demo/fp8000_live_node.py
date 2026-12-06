
"""Live FP8000 pose-log bridge for prototype ROS 2 visualization.

Reads the active Windows GLC pose_log.txt through WSL.
Not a validated real-time surgical interface.
"""

import os
import time

import json
import math
from decimal import Decimal, InvalidOperation

import rclpy
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

from osteofides_final_demo.fp8000_log_parser import (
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
        self.pair_pub = self.create_publisher(String, "/fp8000/demo/paired_probe_tip", 10)
        self.pair_column = None
        self.pair_rows = {}
        self.pair_ready = None
        self.last_pair_key = None
        self.last_pair_received = None
        self.create_timer(0.1, self.check_pair_timeout)
        self.declare_parameter("probe_shaft_mode", "following")
        self._shaft_femur_q = None
        self._fixed_shaft_axis_femur = None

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
            header = self.stream.readline(4096).decode(
                "utf-8-sig", errors="replace"
            ).lstrip("# ").split()
            self.pair_column = header.index("timestamp") if "timestamp" in header else None
            self.pair_rows.clear()
            self.pair_ready = None
            self.last_pair_key = None
            self.last_pair_received = None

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

    def remember_pair_row(self, fields, tool_id, quality, pose):
        column = self.pair_column
        if column is None or column >= len(fields):
            return
        try:
            key = Decimal(fields[column].decode("ascii"))
        except (InvalidOperation, UnicodeDecodeError):
            return
        if not key.is_finite() or (
            self.last_pair_key is not None and key <= self.last_pair_key
        ):
            return
        if self.pair_ready is not None and key <= self.pair_ready[0]:
            return

        rows = self.pair_rows.setdefault(key, {})
        rows[tool_id] = (pose, quality) if tool_id not in rows else (None, quality)
        if PROBE_ID in rows and FEMUR_ID in rows:
            self.pair_ready = (key, self.pair_rows.pop(key))

        while len(self.pair_rows) > 128:
            self.pair_rows.pop(next(iter(self.pair_rows)))

    def publish_pair_report(self, **fields):
        report = {
            "valid": False,
            "source": "FP8000_SAME_GLC_KEY_BENCH",
            "frame_id": "fp8000_femur_tracker_frame",
            "ros_publish_stamp_ns": self.get_clock().now().nanoseconds,
        }
        report.update(fields)
        self.pair_pub.publish(String(data=json.dumps(report, allow_nan=False)))

    def check_pair_timeout(self):
        if self.last_pair_received is None or time.monotonic() - self.last_pair_received > 0.25:
            self.publish_pair_report(reason="no fresh complete pair")

    def publish_newest_pair(self):
        if self.pair_ready is None:
            return
        key, rows = self.pair_ready
        self.pair_ready = None
        self.last_pair_key = key
        self.last_pair_received = time.monotonic()
        for pending_key in list(self.pair_rows):
            if pending_key <= key:
                del self.pair_rows[pending_key]

        probe, probe_q = rows[PROBE_ID]
        femur, femur_q = rows[FEMUR_ID]
        fields = {
            "glc_timestamp": str(key),
            "probe_quality": probe_q if math.isfinite(probe_q) else None,
            "femur_quality": femur_q if math.isfinite(femur_q) else None,
        }
        if probe is None or femur is None:
            self.publish_pair_report(reason="pair failed quality or pose validation", **fields)
            return

        try:
            delta_mm = [tip - origin for tip, origin in
                        zip(probe["tip_mm"], femur["translation_mm"])]
            rotation = Rotation.from_quat(fp8000_quaternion(femur))
            point_m = [float(v / 1000.0) for v in rotation.inv().apply(delta_mm)]
            if not all(math.isfinite(v) for v in point_m):
                raise ValueError("nonfinite paired point")
        except (ValueError, KeyError, TypeError) as exc:
            self.publish_pair_report(reason=f"paired geometry failed: {exc}", **fields)
            return

        self.publish_pair_report(valid=True, position_m=point_m, **fields)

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

                    if not math.isfinite(quality) or quality < self.threshold:
                        newest[tool_id] = None
                        self.remember_pair_row(fields, tool_id, quality, None)
                        continue

                    pose = parse_pose_line(
                        raw.decode('ascii', errors='replace')
                    )

                    if pose is not None and validate_rotation(pose):
                        newest[tool_id] = pose
                    else:
                        newest[tool_id] = None
                    self.remember_pair_row(fields, tool_id, quality, newest[tool_id])

            self.publish_newest_pair()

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
                shaft = Marker()
                shaft.header = marker.header
                shaft.ns, shaft.id = marker.ns, 1
                shaft.action = Marker.DELETE
                self.marker_pub.publish(shaft)

        self.valid_pub[tool_id].publish(Bool(data=valid))

    def check_timeouts(self):
        now = time.monotonic()

        for tool_id in (PROBE_ID, FEMUR_ID):
            if now - self.last_valid[tool_id] > self.timeout:
                self.set_tracking(tool_id, False)

    def publish_probe_shaft(self, tip, tracker_position, tip_marker):
        """Draw a visual-only shaft. It does not enter corridor evaluation."""
        from math import hypot, isfinite
        from scipy.spatial.transform import Rotation

        p = tip.pose.position
        delta = (tracker_position.x - p.x, tracker_position.y - p.y,
                 tracker_position.z - p.z)
        distance = hypot(*delta)
        mode = self.get_parameter("probe_shaft_mode").value

        shaft = Marker()
        shaft.header = tip.header
        shaft.ns, shaft.id = tip_marker.ns, 1

        if mode != "fixed":
            self._fixed_shaft_axis_femur = None

        if mode not in ("following", "fixed") or not isfinite(distance) or distance < 1e-6:
            shaft.action = Marker.DELETE
            self.marker_pub.publish(shaft)
            return

        direction = [component / distance for component in delta]
        if mode == "fixed":
            if self._shaft_femur_q is None or not self.tracked.get(FEMUR_ID, False):
                shaft.action = Marker.DELETE
                self.marker_pub.publish(shaft)
                return
            femur_to_camera = Rotation.from_quat(self._shaft_femur_q)
            if self._fixed_shaft_axis_femur is None:
                self._fixed_shaft_axis_femur = femur_to_camera.inv().apply(direction)
            direction = femur_to_camera.apply(self._fixed_shaft_axis_femur)

        axis = [float(component) for component in direction]
        length = 0.085
        orientation, _ = Rotation.align_vectors([axis], [[0.0, 0.0, 1.0]])
        qx, qy, qz, qw = map(float, orientation.as_quat())

        shaft.type, shaft.action = Marker.CYLINDER, Marker.ADD
        shaft.pose.position.x = float(p.x + axis[0] * length / 2)
        shaft.pose.position.y = float(p.y + axis[1] * length / 2)
        shaft.pose.position.z = float(p.z + axis[2] * length / 2)
        shaft.pose.orientation.x, shaft.pose.orientation.y = qx, qy
        shaft.pose.orientation.z, shaft.pose.orientation.w = qz, qw
        shaft.scale.x = shaft.scale.y = 0.004
        shaft.scale.z = length
        shaft.color.r, shaft.color.g, shaft.color.b = 0.9, 0.9, 0.95
        shaft.color.a = 1.0
        shaft.lifetime = tip_marker.lifetime
        self.marker_pub.publish(shaft)

    def publish_pose(self, tool_id, pose):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'fp8000_camera_frame'

        x, y, z = pose['translation_mm']

        msg.pose.position.x = x / 1000.0
        msg.pose.position.y = y / 1000.0
        msg.pose.position.z = z / 1000.0

        qx, qy, qz, qw = fp8000_quaternion(pose)
        if tool_id == FEMUR_ID:
            self._shaft_femur_q = (qx, qy, qz, qw)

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
            self.publish_probe_shaft(tip, msg.pose.position, marker)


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
