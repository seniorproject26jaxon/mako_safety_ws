from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from mako_safety_core.pointer_tip_transform import PointerTipTransformer


class RiskEvaluatorNode(Node):
    def __init__(self) -> None:
        super().__init__("risk_evaluator_node")
        self.declare_parameter("pointer_source_frame", "blunt_tip_frame")
        self.declare_parameter("femur_frame", "femur_bone_frame")
        self.declare_parameter("tip_scale_to_meters", 0.001)

        src_frame = str(self.get_parameter("pointer_source_frame").value)
        dst_frame = str(self.get_parameter("femur_frame").value)
        scale = float(self.get_parameter("tip_scale_to_meters").value)

        self._transformer = PointerTipTransformer(
            node=self,
            pointer_source_frame=src_frame,
            femur_frame=dst_frame,
            scale_to_meters=scale,
        )

        self._sub = self.create_subscription(
            PointStamped,
            "/pointer_tip_point",
            self._on_pointer_tip_msg,
            10,
        )
        self.get_logger().info(
            f"Iteration 1 ready: {src_frame} -> {dst_frame} (scale={scale})"
        )

    def _on_pointer_tip_msg(self, msg: PointStamped) -> None:
        scale = float(self.get_parameter("tip_scale_to_meters").value)
        raw_xyz = (float(msg.point.x), float(msg.point.y), float(msg.point.z))

        transformed = self._transformer.to_femur_frame(
            tip_xyz_raw=raw_xyz,
            source_frame=msg.header.frame_id or None,
            scale_to_meters=scale,
        )
        if transformed is None:
            return

        self.get_logger().info(
            f"Tip in femur frame: ({transformed[0]:.4f}, {transformed[1]:.4f}, {transformed[2]:.4f}) m"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RiskEvaluatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
