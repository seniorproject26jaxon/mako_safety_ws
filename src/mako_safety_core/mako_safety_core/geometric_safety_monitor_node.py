import numpy as np
import rclpy

import time
from std_msgs.msg import String

from rclpy.qos import QoSProfile, DurabilityPolicy

from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mako_safety_msgs.msg import RiskScore

from mako_safety_core.geometry_utils import (
    calculate_path_deviation,
    classify_safety_state,
)

from tf2_ros import Buffer, TransformListener, TransformException
from tf2_geometry_msgs import do_transform_pose


class GeometricSafetyMonitorNode(Node):
    def __init__(self):
        super().__init__('geometric_safety_monitor_node')

        self.declare_parameter('planned_path_frame', 'mako_base')
        self.expected_frame = self.get_parameter(
            'planned_path_frame'
        ).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Synthetic development path, expressed in meters.
        # NOT a validated surgical plan.
        self.declare_parameter(
            'planned_path_xyz',
            [0.495, 0.200, 0.000, 0.505, 0.200, 0.000]
        )

        path_coordinates = np.asarray(
            self.get_parameter('planned_path_xyz').value,
            dtype=float
        )

        if (
            path_coordinates.ndim != 1
            or path_coordinates.size < 6
            or path_coordinates.size % 3 != 0
            or not np.all(np.isfinite(path_coordinates))
        ):
            raise ValueError(
                'planned_path_xyz must contain at least two '
                '3D points with finite coordinates.'
            )

        self.planned_path = path_coordinates.reshape(-1, 3)

        # Provisional demonstration thresholds, in millimeters.
        # NOT validated surgical safety requirements.
        self.warning_threshold_mm = 0.5
        self.halt_threshold_mm = 1.0

        self.subscription = self.create_subscription(
            PoseStamped,
            '/perception/tool_pose',
            self.pose_callback,
            10
        )

        self.publisher_ = self.create_publisher(
            RiskScore,
            '/safety/geometric_risk_score',
            10
        )

        # Tracking-health monitoring for the synthetic prototype.
        self.declare_parameter('tracking_timeout_sec', 0.5)
        self.tracking_timeout_sec = float(
            self.get_parameter('tracking_timeout_sec').value
        )

        # Maximum permitted source-pose age, in seconds.
        # Requires timestamps in the ROS clock domain.
        self.declare_parameter('max_pose_age_sec', 0.5)
        self.max_pose_age_sec = float(
            self.get_parameter('max_pose_age_sec').value
        )

        if not np.isfinite(self.max_pose_age_sec) or self.max_pose_age_sec <= 0:
            raise ValueError('max_pose_age_sec must be positive and finite.')

        # Allow a small amount of future timestamp skew.
        self.declare_parameter('future_pose_tolerance_sec', 0.05)
        self.future_pose_tolerance_sec = float(
            self.get_parameter('future_pose_tolerance_sec').value
        )

        if (
            not np.isfinite(self.future_pose_tolerance_sec)
            or self.future_pose_tolerance_sec < 0
        ):
            raise ValueError(
                'future_pose_tolerance_sec must be nonnegative and finite.'
            )

        if not np.isfinite(self.tracking_timeout_sec) or self.tracking_timeout_sec <= 0:
            raise ValueError('tracking_timeout_sec must be positive and finite.')

        self.last_valid_pose_time = None
        self.tracking_state = 'WAITING'

        tracking_status_qos = QoSProfile(depth=1)
        tracking_status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.tracking_status_publisher = self.create_publisher(
            String,
            '/safety/geometric_tracking_status',
            tracking_status_qos
        )

        # Publish the initial state for monitoring subscribers.
        initial_status = String()
        initial_status.data = self.tracking_state
        self.tracking_status_publisher.publish(initial_status)
        self.tracking_timer = self.create_timer(
            0.1,
            self.check_tracking_timeout
        )

        self.get_logger().info('Geometric safety monitor initialized.')

    def set_tracking_state(self, new_state):
        if new_state == self.tracking_state:
            return

        self.tracking_state = new_state

        status_msg = String()
        status_msg.data = new_state
        self.tracking_status_publisher.publish(status_msg)

        self.get_logger().info(
            f'Tracking state changed to: {new_state}'
        )

    def check_tracking_timeout(self):
        if self.last_valid_pose_time is None:
            return

        elapsed = time.monotonic() - self.last_valid_pose_time

        if elapsed > self.tracking_timeout_sec:
            self.set_tracking_state('STALE')

    def pose_callback(self, msg):
        # Validate measurement freshness using the ROS clock.
        stamp = msg.header.stamp

        if stamp.sec == 0 and stamp.nanosec == 0:
            self.get_logger().warning(
                'Rejecting tool pose with a zero timestamp.'
            )
            return

        now = self.get_clock().now()
        pose_time = rclpy.time.Time.from_msg(stamp)
        pose_age_sec = (now - pose_time).nanoseconds / 1e9

        if pose_age_sec > self.max_pose_age_sec:
            self.get_logger().warning(
                f'Rejecting stale tool pose: age={pose_age_sec:.3f}s.'
            )
            return

        if pose_age_sec < -self.future_pose_tolerance_sec:
            self.get_logger().warning(
                f'Rejecting future-dated tool pose: age={pose_age_sec:.3f}s.'
            )
            return
        if not msg.header.frame_id.strip():
            self.get_logger().warning(
                'Rejecting tool pose with an empty coordinate frame.'
            )
            return
        if msg.header.frame_id != self.expected_frame:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.expected_frame,
                    msg.header.frame_id,
                    rclpy.time.Time.from_msg(msg.header.stamp),
                )
                msg = PoseStamped(
                    header=msg.header,
                    pose=do_transform_pose(msg.pose, transform),
                )
                msg.header.frame_id = self.expected_frame

            except TransformException as error:
                self.get_logger().warning(
                    f'Cannot transform pose into {self.expected_frame}: {error}'
                )
                return

        observed_point = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])

        if not np.all(np.isfinite(observed_point)):
            self.get_logger().warning(
                'Rejecting tool pose with non-finite coordinates.'
            )
            return
        try:
            _, deviation_m = calculate_path_deviation(
                observed_point,
                self.planned_path
            )
        except ValueError as error:
            self.get_logger().error(f'Invalid geometry input: {error}')
            return

        deviation_mm = float(deviation_m * 1000.0)

        safety_state = classify_safety_state(
            deviation_mm,
            self.warning_threshold_mm,
            self.halt_threshold_mm,
        )

        risk_msg = RiskScore()
        risk_msg.header = msg.header
        risk_msg.deviation_mm = deviation_mm
        risk_msg.risk_scalar = deviation_mm / self.halt_threshold_mm
        risk_msg.safety_state = safety_state

        # Velocity estimation is not implemented yet.
        risk_msg.velocity_mm_s = float('nan')

        self.last_valid_pose_time = time.monotonic()
        self.set_tracking_state('ACTIVE')

        self.publisher_.publish(risk_msg)

        self.get_logger().info(
            f'State: {safety_state} | '
            f'Path deviation: {deviation_mm:.3f} mm'
        )


def main(args=None):
    rclpy.init(args=args)
    node = GeometricSafetyMonitorNode()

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
