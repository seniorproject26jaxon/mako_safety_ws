from typing import Optional, Tuple

from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
import tf2_geometry_msgs  # noqa: F401 - registers PointStamped transforms
from tf2_ros import Buffer, TransformException, TransformListener


class PointerTipTransformer:
    """
    Transforms MakoBluntProbe (ID 8110800, model 110800) tip coordinates
    into the MakoFemurTracker / registered femur frame (ID 8112210, model 112210).
    """

    def __init__(
        self,
        node: Node,
        pointer_source_frame: str = "blunt_tip_frame",
        femur_frame: str = "femur_bone_frame",
        scale_to_meters: float = 0.001,
        lookup_timeout_sec: float = 0.1,
    ) -> None:
        self._node = node
        self.pointer_source_frame = pointer_source_frame
        self.femur_frame = femur_frame
        self.scale_to_meters = float(scale_to_meters)
        self._timeout = Duration(seconds=float(lookup_timeout_sec))

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._node)

    def to_femur_frame(
        self,
        tip_xyz_raw: Tuple[float, float, float],
        source_frame: Optional[str] = None,
        target_frame: Optional[str] = None,
        scale_to_meters: Optional[float] = None,
    ) -> Optional[Tuple[float, float, float]]:
        """Convert raw pointer tip coordinates into target_frame in meters."""
        src = source_frame or self.pointer_source_frame
        dst = target_frame or self.femur_frame
        scale = self.scale_to_meters if scale_to_meters is None else float(scale_to_meters)

        pt_in = PointStamped()
        pt_in.header.frame_id = src
        pt_in.header.stamp = Time().to_msg()
        pt_in.point.x = float(tip_xyz_raw[0]) * scale
        pt_in.point.y = float(tip_xyz_raw[1]) * scale
        pt_in.point.z = float(tip_xyz_raw[2]) * scale

        try:
            pt_out = self._tf_buffer.transform(
                pt_in, dst, timeout=self._timeout
            )
            return (
                float(pt_out.point.x),
                float(pt_out.point.y),
                float(pt_out.point.z),
            )
        except TransformException as exc:
            self._node.get_logger().warn(
                f"TF transform '{src}' -> '{dst}' failed: {exc}",
                throttle_duration_sec=1.0,
            )
            return None
