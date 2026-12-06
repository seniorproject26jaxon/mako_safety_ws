"""Connect donor corridor geometry to the Iterations 1–7 latch for bench use."""

from dataclasses import replace
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from mako_safety_core.deterministic_safety_logic import (
    DeterministicSafetyPolicy,
    DeterministicSafetyState,
    step_deterministic_safety,
)
from mako_safety_core.intervention_mapper import (
    InterventionPolicy,
    map_safety_to_intervention,
)
from mako_safety_core.geometric_deviator import (
    GeometricDeviationPolicy,
    evaluate_3d_deviation,
)
from mako_safety_core.measurement_validity import (
    ValidityConfig, evaluate_measurement_validity, stamp_to_sec,
)
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from osteofides_final_demo.cutting_corridor_geometry import signed_box_clearance_mm


def xyz(v):
    return np.array([v.x, v.y, v.z])


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


class SliverMeasurement(Node):
    def __init__(self):
        super().__init__("demo_sliver_measurement")
        self.samples = {}
        self.tip_input = self.declare_parameter("tip_input", "paired").value
        if self.tip_input not in ("legacy_tf", "paired"):
            raise ValueError("tip_input must be legacy_tf or paired")
        self.paired_report = None
        if self.tip_input == "paired":
            self.create_subscription(
                String, "/fp8000/demo/paired_probe_tip", self.on_paired_tip, 10,
            )
        self.sliver = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.holder = DeterministicSafetyState()
        self.template = evaluate_3d_deviation(
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), GeometricDeviationPolicy()
        )
        self.last_stamp_ns = None
        self.decision = None

        for name in ("probe", "femur"):
            self.create_subscription(
                Bool, f"/fp8000/live/{name}_tracking_valid",
                lambda msg, name=name: self.remember(name, msg.data), 10,
            )
        self.create_subscription(
            PoseStamped, "/fp8000/live/probe_tip_pose",
            lambda msg: self.remember("tip", msg), 10,
        )
        self.create_subscription(
            Marker, "/fp8000/experimental/resection_plane", self.on_sliver, 10,
        )
        self.output = self.create_publisher(
            String, "/osteofides/demo/corridor_decision", 10,
        )
        self.create_timer(0.1, self.tick)

    def remember(self, name, value):
        self.samples[name] = (value, time.monotonic())

    def on_sliver(self, msg):
        self.sliver = (
            msg if msg.type == Marker.CUBE and msg.action == Marker.ADD else None
        )

    def on_paired_tip(self, msg):
        try:
            report = json.loads(msg.data)
        except json.JSONDecodeError:
            report = None
        self.paired_report = (report, time.monotonic())

    def paired_point(self):
        if self.paired_report is None:
            raise ValueError("waiting for paired FP8000 tip")
        report, received = self.paired_report
        if time.monotonic() - received > 0.25:
            raise ValueError("paired FP8000 stream stale")
        if not isinstance(report, dict):
            raise ValueError("malformed paired FP8000 report")
        if report.get("valid") is not True:
            raise ValueError(report.get("reason", "FP8000 pair invalid"))
        if (report.get("source") != "FP8000_SAME_GLC_KEY_BENCH"
                or report.get("frame_id") != "fp8000_femur_tracker_frame"):
            raise ValueError("unexpected paired tip source or frame")

        stamp_ns = report.get("ros_publish_stamp_ns")
        if not isinstance(stamp_ns, int) or stamp_ns <= 0:
            raise ValueError("invalid paired ROS publish stamp")
        try:
            point = np.asarray(report.get("position_m"), dtype=float)
        except (TypeError, ValueError):
            raise ValueError("malformed paired position") from None
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError("invalid paired position")

        validity = evaluate_measurement_validity(
            float(point[0]), float(point[1]), float(point[2]),
            stamp_ns * 1e-9, self.get_clock().now().nanoseconds * 1e-9,
            ValidityConfig(), 1.0,
        )
        if not validity.is_valid:
            raise ValueError(f"paired tip rejected: {getattr(validity, 'reason', 'invalid')}")
        return stamp_ns, point

    def legacy_point(self):
        if self.sliver is None:
            raise ValueError("waiting for sliver marker")
        for name in ("probe", "femur", "tip"):
            if name not in self.samples or time.monotonic() - self.samples[name][1] > 0.5:
                raise ValueError(f"{name} data missing or stale")
        if not self.samples["probe"][0] or not self.samples["femur"][0]:
            raise ValueError("tracking unavailable")

        tip = self.samples["tip"][0]
        stamp = Time.from_msg(tip.header.stamp)
        validity = evaluate_measurement_validity(
            float(tip.pose.position.x),
            float(tip.pose.position.y),
            float(tip.pose.position.z),
            stamp_to_sec(tip.header.stamp.sec, tip.header.stamp.nanosec),
            self.get_clock().now().nanoseconds * 1e-9,
            ValidityConfig(),
            1.0,  # FP8000 already publishes meters.
        )
        if not validity.is_valid:
            raise ValueError(f"tip validity rejected: {getattr(validity, 'reason', 'invalid')}")
        if tip.header.frame_id != "fp8000_camera_frame":
            raise ValueError("unexpected tip frame")
        if self.last_stamp_ns is not None and stamp.nanoseconds < self.last_stamp_ns:
            raise ValueError("tip timestamp moved backwards")

        sliver = self.sliver
        if sliver.header.frame_id != "fp8000_femur_tracker_frame":
            raise ValueError("unexpected sliver frame")

        tf = self.tf.lookup_transform(sliver.header.frame_id, tip.header.frame_id, stamp)
        point = rotation(tf.transform.rotation).apply(xyz(tip.pose.position))
        point += xyz(tf.transform.translation)
        return stamp.nanoseconds, point

    def measure(self):
        sliver = self.sliver
        if sliver is None:
            raise ValueError("waiting for sliver marker")
        if sliver.header.frame_id != "fp8000_femur_tracker_frame":
            raise ValueError("unexpected sliver frame")

        if self.tip_input == "paired":
            stamp_ns, point = self.paired_point()
        else:
            stamp_ns, point = self.legacy_point()
        if self.last_stamp_ns is not None and stamp_ns < self.last_stamp_ns:
            raise ValueError("tip timestamp moved backwards")

        local_mm = 1000.0 * rotation(sliver.pose.orientation).inv().apply(
            point - xyz(sliver.pose.position)
        )
        half_mm = 500.0 * xyz(sliver.scale)
        if (
            not np.all(np.isfinite(local_mm))
            or not np.all(np.isfinite(half_mm))
            or np.any(half_mm <= 0)
        ):
            raise ValueError("invalid corridor geometry")

        box_clearance = float(signed_box_clearance_mm(
            local_mm, np.zeros(3), half_mm, np.eye(3)
        ))
        h, z = float(half_mm[2]), float(local_mm[2])
        shaft_face_clearance = h - z
        nominal_clearance = shaft_face_clearance - 1.0

        if box_clearance < 0.0:
            state, reason = "HALT", "OUTSIDE_CORRIDOR"
        elif shaft_face_clearance <= 0.0:
            state, reason = "HALT", "AT_SHAFT_FACE"
        elif nominal_clearance <= 1.0:
            state, reason = "WARNING", "SHAFT_WARNING_BAND"
        else:
            state, reason = "NORMAL", "INSIDE_CORRIDOR"

        # For in-corridor points this distance increases toward the shaft.
        # The latch uses <=, so use the float just below the recovery plane.
        axial_distance = abs(z + h)
        clear_limit = math.nextafter(2.0 * h - 1.0, -math.inf)
        evidence = replace(
            self.template, valid=True, state=state,
            deviation_mm=axial_distance, reason=reason,
        )
        return stamp_ns, evidence, clear_limit, box_clearance, nominal_clearance

    def step(self, evidence, valid, clear_limit):
        self.decision = step_deterministic_safety(
            self.holder, evidence, valid,
            DeterministicSafetyPolicy(
                clear_halt_max_dev_mm=clear_limit,
                required_clear_samples=3,
            ),
        )
        self.holder = self.decision.next_state_holder

    def tick(self):
        try:
            stamp, evidence, limit, box, nominal = self.measure()
            fresh = stamp != self.last_stamp_ns
            if fresh:
                self.step(evidence, True, limit)
                self.last_stamp_ns = stamp
            report = {
                "valid": True,
                "new_sample": fresh,
                "tip_ros_stamp_ns": stamp,
                "geometry_state": evidence.state,
                "geometry_reason": evidence.reason,
                "box_clearance_mm": round(box, 3),
                "shaft_clearance_from_nominal_mm": round(nominal, 3),
            }
        except (TransformException, ValueError) as exc:
            evidence = replace(
                self.template, valid=False, state="INVALID", reason=str(exc)
            )
            self.step(evidence, False, 0.0)
            report = {"valid": False, "reason": str(exc)}

        report.update(
            mode="FP8000_REFERENCE_ONLY_BENCH",
            tip_input=self.tip_input,
            independent_agreement="NOT_EVALUATED",
            state=self.decision.state,
            halt_latched=self.decision.halt_latched,
            clear_streak=self.decision.clear_streak,
            decision_reason=self.decision.reason,
        )
        intervention = map_safety_to_intervention(
            self.decision.state,
            self.decision.halt_latched,
            InterventionPolicy(),
        )
        report["bench_intervention"] = {
            "mode": intervention.mode,
            "speed_scale": float(intervention.speed_scale),
        }
        self.output.publish(String(data=json.dumps(report)))


def main():
    rclpy.init()
    node = SliverMeasurement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
