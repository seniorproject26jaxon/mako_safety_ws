#!/usr/bin/env python3
import math, os
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray
from mako_safety_core.deterministic_safety_logic import (
    DeterministicSafetyPolicy,
    DeterministicSafetyState,
    step_deterministic_safety,
)
from mako_safety_core.geometric_deviator import GeometricDeviationPolicy, evaluate_3d_deviation
from mako_safety_core.intervention_mapper import InterventionPolicy, map_safety_to_intervention
from mako_safety_core.measurement_validity import ValidityConfig, evaluate_measurement_validity, stamp_to_sec


def _rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class SurgeonHudVizNode(Node):
    def __init__(self):
        super().__init__("surgeon_hud_viz_node")
        for k, v in [
            ("femur_frame", "femur_bone_frame"),
            ("pointer_source_frame", "blunt_tip_frame"),
            ("tip_scale_to_meters", 0.001),
            ("mesh_scale_to_meters", 0.001),
            ("ref_point_mm", [0.0, 0.0, -150.0]),
            ("warning_dist_mm", 3.0),
            ("halt_dist_mm", 5.0),
            ("clear_halt_max_dev_mm", 1.5),
            ("required_clear_samples", 3),
            ("warning_speed_scale", 0.25),
            ("publish_rate_hz", 20.0),
        ]:
            self.declare_parameter(k, v)
        share = get_package_share_directory("mako_hardware_bridge")
        self.mesh_resource = f"file://{os.path.join(share, 'meshes', 'femur.ply')}"
        self._tf_buf, self._safety_state = tf2_ros.Buffer(), DeterministicSafetyState()
        self._tf_sub = tf2_ros.TransformListener(self._tf_buf, self)
        self._tip_m, self._state, self._mode, self._scale = (0.0, 0.0, -0.150), "NORMAL", "NONE", 1.0
        self._dev_mm, self._margin_mm, self._latched, self._streak, self._req = 0.0, -5.0, False, 0, 3
        self._mpub = self.create_publisher(MarkerArray, "/surgeon_hud_markers", 10)
        self._spub = self.create_publisher(String, "/surgeon_hud_status", 10)
        self._sub = self.create_subscription(PointStamped, "/pointer_tip_point", self._on_tip, 10)
        self._tmr = self.create_timer(
            1.0 / max(5.0, float(self.get_parameter("publish_rate_hz").value)), self._pub
        )

    def _ref_m(self):
        r = list(self.get_parameter("ref_point_mm").value)
        return tuple(
            float(r[i]) * 0.001 if i < len(r) else (0.0 if i < 2 else -0.150) for i in range(3)
        )

    def _on_tip(self, msg):
        sc = float(self.get_parameter("tip_scale_to_meters").value)
        ff = str(self.get_parameter("femur_frame").value)
        sf = msg.header.frame_id or str(self.get_parameter("pointer_source_frame").value)
        now_s = float(self.get_clock().now().nanoseconds) * 1e-9
        st_s = stamp_to_sec(msg.header.stamp.sec, msg.header.stamp.nanosec)
        val = evaluate_measurement_validity(
            float(msg.point.x), float(msg.point.y), float(msg.point.z), st_s, now_s, ValidityConfig(), sc
        )
        raw_m = (float(msg.point.x) * sc, float(msg.point.y) * sc, float(msg.point.z) * sc)
        tip_m = raw_m
        if sf != ff:
            try:
                tf = self._tf_buf.lookup_transform(ff, sf, rclpy.time.Time())
                tip_m = (
                    raw_m[0] + tf.transform.translation.x,
                    raw_m[1] + tf.transform.translation.y,
                    raw_m[2] + tf.transform.translation.z,
                )
            except Exception:
                pass
        if val.is_valid and all(math.isfinite(v) for v in tip_m):
            self._tip_m = tip_m
        ref_m = self._ref_m()
        t_mm = tuple(v * 1000.0 for v in self._tip_m) if val.is_valid else (float("nan"),) * 3
        dev = evaluate_3d_deviation(
            t_mm,
            tuple(v * 1000.0 for v in ref_m),
            GeometricDeviationPolicy(
                warning_dist_mm=float(self.get_parameter("warning_dist_mm").value),
                halt_dist_mm=float(self.get_parameter("halt_dist_mm").value),
            ),
        )
        req = int(self.get_parameter("required_clear_samples").value)
        dec = step_deterministic_safety(
            self._safety_state,
            dev,
            val.is_valid,
            DeterministicSafetyPolicy(
                clear_halt_max_dev_mm=float(self.get_parameter("clear_halt_max_dev_mm").value),
                required_clear_samples=req,
            ),
        )
        self._safety_state = dec.next_state_holder
        iv = map_safety_to_intervention(
            dec.state,
            dec.halt_latched,
            InterventionPolicy(warning_speed_scale=float(self.get_parameter("warning_speed_scale").value)),
        )
        (
            self._state,
            self._mode,
            self._scale,
            self._latched,
            self._streak,
            self._req,
        ) = (dec.state, iv.mode, iv.speed_scale, dec.halt_latched, dec.clear_streak, req)
        if math.isfinite(dev.deviation_mm):
            self._dev_mm, self._margin_mm = dev.deviation_mm, dev.margin_to_halt_mm

    def _pub(self):
        now, ff = self.get_clock().now().to_msg(), str(self.get_parameter("femur_frame").value)
        ms = float(self.get_parameter("mesh_scale_to_meters").value)
        wm = float(self.get_parameter("warning_dist_mm").value) * 0.001
        hm = float(self.get_parameter("halt_dist_mm").value) * 0.001
        ref_m, tip_m = self._ref_m(), self._tip_m
        col = (
            _rgba(0.95, 0.15, 0.15, 0.95)
            if self._state == "HALT"
            else (
                _rgba(0.98, 0.72, 0.08, 0.92)
                if self._state == "WARNING"
                else (_rgba(0.75, 0.25, 0.90, 0.92) if self._state == "INVALID" else _rgba(0.15, 0.85, 0.45, 0.88))
            )
        )
        bone = Marker()
        bone.header.frame_id, bone.header.stamp, bone.ns, bone.id, bone.type, bone.action = (
            ff,
            now,
            "hud",
            1,
            Marker.MESH_RESOURCE,
            Marker.ADD,
        )
        bone.mesh_resource, bone.mesh_use_embedded_materials, bone.pose.orientation.w = (
            self.mesh_resource,
            False,
            1.0,
        )
        bone.scale.x = bone.scale.y = bone.scale.z = ms
        bone.color = _rgba(0.88, 0.78, 0.62, 0.85)

        zones = []
        for mid, rad, rgba in [
            (2, wm, _rgba(0.98, 0.72, 0.08, 0.18)),
            (3, hm, _rgba(0.95, 0.15, 0.15, 0.25)),
        ]:
            z = Marker()
            z.header.frame_id, z.header.stamp, z.ns, z.id, z.type, z.action = (
                ff,
                now,
                "hud",
                mid,
                Marker.SPHERE,
                Marker.ADD,
            )
            z.pose.position.x, z.pose.position.y, z.pose.position.z, z.pose.orientation.w = (
                ref_m[0],
                ref_m[1],
                ref_m[2],
                1.0,
            )
            z.scale.x = z.scale.y = z.scale.z = rad * 2.0
            z.color = rgba
            zones.append(z)

        tip = Marker()
        tip.header.frame_id, tip.header.stamp, tip.ns, tip.id, tip.type, tip.action = (
            ff,
            now,
            "hud",
            4,
            Marker.SPHERE,
            Marker.ADD,
        )
        tip.pose.position.x, tip.pose.position.y, tip.pose.position.z, tip.pose.orientation.w = (
            tip_m[0],
            tip_m[1],
            tip_m[2],
            1.0,
        )
        tip.scale.x = tip.scale.y = tip.scale.z = 0.004
        tip.color = col

        line = Marker()
        line.header.frame_id, line.header.stamp, line.ns, line.id, line.type, line.action = (
            ff,
            now,
            "hud",
            5,
            Marker.LINE_STRIP,
            Marker.ADD,
        )
        line.pose.orientation.w, line.scale.x, line.color = 1.0, 0.0012, col
        line.points = [
            Point(x=tip_m[0], y=tip_m[1], z=tip_m[2]),
            Point(x=ref_m[0], y=ref_m[1], z=ref_m[2]),
        ]

        shaft_len = 0.085
        shaft = Marker()
        shaft.header.frame_id, shaft.header.stamp, shaft.ns, shaft.id, shaft.type, shaft.action = (
            ff,
            now,
            "hud",
            7,
            Marker.CYLINDER,
            Marker.ADD,
        )
        shaft.pose.position.x = tip_m[0]
        shaft.pose.position.y = tip_m[1]
        shaft.pose.position.z = tip_m[2] + (shaft_len * 0.5)
        shaft.pose.orientation.w = 1.0
        shaft.scale.x = shaft.scale.y = 0.0024
        shaft.scale.z = shaft_len
        shaft.color = _rgba(0.75, 0.80, 0.86, 0.95)

        if self._state in ("HALT", "INVALID"):
            state_rgba = _rgba(1.0, 0.15, 0.15, 1.0)
        elif self._state == "WARNING":
            state_rgba = _rgba(1.0, 0.85, 0.10, 1.0)
        else:
            state_rgba = _rgba(0.15, 0.95, 0.45, 1.0)

        tip.color = state_rgba

        speed_mph = 0.0 if self._state in ("HALT", "INVALID") else (self._scale * 5.0)
        latch_str = f"[{self._streak}/{self._req}]" if self._latched else ""
        txt = (
            f"STATE:{self._state.upper()}{latch_str}\n"
            f"DEV:{self._dev_mm:.2f}MM\n"
            f"SPEED:{speed_mph:.2f}MPH\n"
            f"MARGIN:{self._margin_mm:+.2f}MM"
        ).upper()
        hud = Marker()
        hud.header.frame_id, hud.header.stamp, hud.ns, hud.id, hud.type, hud.action = (
            ff,
            now,
            "hud",
            6,
            Marker.TEXT_VIEW_FACING,
            Marker.ADD,
        )
        hud.pose.position.x, hud.pose.position.y, hud.pose.position.z, hud.pose.orientation.w = (
            ref_m[0] - 0.060,
            ref_m[1],
            ref_m[2] + 0.020,
            1.0,
        )
        hud.scale.z, hud.color, hud.text = 0.012, state_rgba, txt

        self._mpub.publish(MarkerArray(markers=[bone] + zones + [tip, shaft, line, hud]))
        self._spub.publish(String(data=txt))


def main(args=None):
    rclpy.init(args=args)
    n = SurgeonHudVizNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
