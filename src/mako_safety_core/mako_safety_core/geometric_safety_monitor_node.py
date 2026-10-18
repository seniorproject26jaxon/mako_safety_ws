import numpy as np
import rclpy

from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from mako_safety_msgs.msg import RiskScore

from mako_safety_core.geometry_utils import calculate_path_deviation


class GeometricSafetyMonitorNode(Node):
    def __init__(self):
        super().__init__('geometric_safety_monitor_node')

        self.expected_frame = 'mako_base'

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

        self.get_logger().info('Geometric safety monitor initialized.')

    def pose_callback(self, msg):
        if msg.header.frame_id != self.expected_frame:
            self.get_logger().warning(
                f'Ignoring pose in frame {msg.header.frame_id!r}; '
                f'expected {self.expected_frame!r}.'
            )
            return

        observed_point = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])

        try:
            _, deviation_m = calculate_path_deviation(
                observed_point,
                self.planned_path
            )
        except ValueError as error:
            self.get_logger().error(f'Invalid geometry input: {error}')
            return

        deviation_mm = float(deviation_m * 1000.0)

        if deviation_mm >= self.halt_threshold_mm:
            safety_state = 'HALT'
        elif deviation_mm >= self.warning_threshold_mm:
            safety_state = 'WARNING'
        else:
            safety_state = 'NOMINAL'

        risk_msg = RiskScore()
        risk_msg.header = msg.header
        risk_msg.deviation_mm = deviation_mm
        risk_msg.risk_scalar = deviation_mm / self.halt_threshold_mm
        risk_msg.safety_state = safety_state

        # Velocity estimation is not implemented yet.
        risk_msg.velocity_mm_s = float('nan')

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
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()