from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from mako_safety_core.deterministic_safety_logic import (
    DeterministicSafetyPolicy,
    DeterministicSafetyState,
    step_deterministic_safety,
)
from mako_safety_core.geometric_deviator import (
    GeometricDeviationPolicy,
    GeometricDeviationResult,
    evaluate_3d_deviation,
)
from mako_safety_core.intervention_mapper import (
    InterventionPolicy,
    map_safety_to_intervention,
)
from mako_safety_core.measurement_validity import (
    ValidityConfig,
    evaluate_measurement_validity,
    stamp_to_sec,
)
from mako_safety_core.ols_reference_contract import BLUNT_PROBE_SPEC, FEMUR_TRACKER_SPEC
from mako_safety_core.pointer_tip_transform import PointerTipTransformer


class RiskEvaluatorNode(Node):
    def __init__(self) -> None:
        super().__init__("risk_evaluator_node")
        self.declare_parameter("pointer_source_frame", "blunt_tip_frame")
        self.declare_parameter("femur_frame", "femur_bone_frame")
        self.declare_parameter("tip_scale_to_meters", 0.001)
        self.declare_parameter("max_measurement_age_sec", 0.25)
        self.declare_parameter("max_future_skew_sec", 0.05)
        self.declare_parameter("allow_zero_stamp", False)
        self.declare_parameter("max_abs_coord_m", 10.0)
        self.declare_parameter("ref_point_mm", [0.0, 0.0, -150.0])
        self.declare_parameter("warning_dist_mm", 3.0)
        self.declare_parameter("halt_dist_mm", 5.0)
        self.declare_parameter("latch_halt", True)
        self.declare_parameter("clear_halt_max_dev_mm", 1.5)
        self.declare_parameter("required_clear_samples", 3)
        self.declare_parameter("invalid_holds_halt", True)
        self.declare_parameter("warning_speed_scale", 0.25)
        self.declare_parameter("halt_speed_scale", 0.0)
        self.declare_parameter("invalid_speed_scale", 0.0)
        self.declare_parameter("warning_requires_ack", False)
        self.declare_parameter("halt_asserts_stop", True)
        self.declare_parameter("invalid_asserts_stop", True)

        src_frame = str(self.get_parameter("pointer_source_frame").value)
        dst_frame = str(self.get_parameter("femur_frame").value)
        scale = float(self.get_parameter("tip_scale_to_meters").value)

        self._transformer = PointerTipTransformer(
            node=self, pointer_source_frame=src_frame, femur_frame=dst_frame, scale_to_meters=scale
        )
        self._safety_state = DeterministicSafetyState()
        self._sub = self.create_subscription(PointStamped, "/pointer_tip_point", self._on_pointer_tip_msg, 10)
        self.get_logger().info(
            f"Iteration 7 (OLS: {BLUNT_PROBE_SPEC.unique_id}/{FEMUR_TRACKER_SPEC.unique_id}) ready: "
            f"{src_frame} -> {dst_frame} (scale={scale})"
        )

    def _build_validity_config(self) -> ValidityConfig:
        return ValidityConfig(
            max_age_sec=float(self.get_parameter("max_measurement_age_sec").value),
            max_future_skew_sec=float(self.get_parameter("max_future_skew_sec").value),
            allow_zero_stamp=bool(self.get_parameter("allow_zero_stamp").value),
            max_abs_coord_m=float(self.get_parameter("max_abs_coord_m").value),
        )

    def _build_deviation_policy(self) -> GeometricDeviationPolicy:
        return GeometricDeviationPolicy(
            warning_dist_mm=float(self.get_parameter("warning_dist_mm").value),
            halt_dist_mm=float(self.get_parameter("halt_dist_mm").value),
        )

    def _build_deterministic_policy(self) -> DeterministicSafetyPolicy:
        return DeterministicSafetyPolicy(
            latch_halt=bool(self.get_parameter("latch_halt").value),
            clear_halt_max_dev_mm=float(self.get_parameter("clear_halt_max_dev_mm").value),
            required_clear_samples=int(self.get_parameter("required_clear_samples").value),
            invalid_holds_halt=bool(self.get_parameter("invalid_holds_halt").value),
        )

    def _build_intervention_policy(self) -> InterventionPolicy:
        return InterventionPolicy(
            warning_speed_scale=float(self.get_parameter("warning_speed_scale").value),
            halt_speed_scale=float(self.get_parameter("halt_speed_scale").value),
            invalid_speed_scale=float(self.get_parameter("invalid_speed_scale").value),
            warning_requires_ack=bool(self.get_parameter("warning_requires_ack").value),
            halt_asserts_stop=bool(self.get_parameter("halt_asserts_stop").value),
            invalid_asserts_stop=bool(self.get_parameter("invalid_asserts_stop").value),
        )

    def _apply_deterministic_step(
        self,
        deviation: GeometricDeviationResult,
        measurement_valid: bool,
        coord_summary: str,
        age_sec: float,
    ) -> None:
        decision = step_deterministic_safety(
            prev=self._safety_state,
            deviation=deviation,
            measurement_valid=measurement_valid,
            policy=self._build_deterministic_policy(),
        )
        self._safety_state = decision.next_state_holder
        intervention = map_safety_to_intervention(
            state=decision.state,
            halt_latched=decision.halt_latched,
            policy=self._build_intervention_policy(),
        )
        log_msg = (
            f"{coord_summary} | state={decision.state} ({decision.previous_state}->{decision.state}) "
            f"action={decision.action} latched={decision.halt_latched} streak={decision.clear_streak} | "
            f"intervention={intervention.mode} scale={intervention.speed_scale:.2f} "
            f"stop={intervention.assert_stop} active={intervention.intervention_active} "
            f"reason={decision.reason}/{intervention.reason} [age={age_sec:.4f}s]"
        )
        if decision.state in ("HALT", "INVALID"):
            self.get_logger().error(log_msg, throttle_duration_sec=0.5)
        elif decision.state == "WARNING":
            self.get_logger().warn(log_msg, throttle_duration_sec=0.5)
        else:
            self.get_logger().info(log_msg, throttle_duration_sec=1.0)

    def _on_pointer_tip_msg(self, msg: PointStamped) -> None:
        scale = float(self.get_parameter("tip_scale_to_meters").value)
        raw_xyz = (float(msg.point.x), float(msg.point.y), float(msg.point.z))
        stamp_sec_val = stamp_to_sec(msg.header.stamp.sec, msg.header.stamp.nanosec)
        now_sec_val = float(self.get_clock().now().nanoseconds) * 1e-9

        validity = evaluate_measurement_validity(
            x=raw_xyz[0], y=raw_xyz[1], z=raw_xyz[2],
            stamp_sec_val=stamp_sec_val, now_sec_val=now_sec_val,
            config=self._build_validity_config(), scale_to_meters=scale,
        )
        if not validity.is_valid:
            invalid_dev = evaluate_3d_deviation(
                (float("nan"), float("nan"), float("nan")), (0.0, 0.0, 0.0), self._build_deviation_policy()
            )
            self._apply_deterministic_step(
                invalid_dev, False, f"Rejected /pointer_tip_point ({validity.reason})", validity.age_sec
            )
            return

        transformed = self._transformer.to_femur_frame(
            tip_xyz_raw=raw_xyz, source_frame=msg.header.frame_id or None, scale_to_meters=scale
        )
        if transformed is None:
            return

        point_mm = (transformed[0] * 1000.0, transformed[1] * 1000.0, transformed[2] * 1000.0)
        raw_ref = list(self.get_parameter("ref_point_mm").value)
        ref_mm = (
            float(raw_ref[0]) if len(raw_ref) > 0 else 0.0,
            float(raw_ref[1]) if len(raw_ref) > 1 else 0.0,
            float(raw_ref[2]) if len(raw_ref) > 2 else 0.0,
        )
        dev_res = evaluate_3d_deviation(point_mm, ref_mm, self._build_deviation_policy())
        self._apply_deterministic_step(
            dev_res,
            True,
            f"Tip=({transformed[0]:.4f}, {transformed[1]:.4f}, {transformed[2]:.4f})m "
            f"dev={dev_res.deviation_mm:.2f}mm margin={dev_res.margin_to_halt_mm:+.2f}mm risk={dev_res.risk_scalar:.2f}",
            validity.age_sec,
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
