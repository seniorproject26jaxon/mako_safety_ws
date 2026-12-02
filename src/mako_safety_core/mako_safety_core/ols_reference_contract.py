from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Dict, Mapping, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class OlsToolSpec:
    unique_id: int
    model_number: str
    name: str
    instrument_name: str
    tool_type: str
    tool_type_id: int
    expected_fiducials: int
    min_visible_fiducials: int
    fiducial_radius_mm: float
    max_fiducial_angle_deg: float
    tip_offset_mm: Tuple[float, float, float]
    ros_frame_id: str


@dataclass(frozen=True)
class OlsLocalizationSettings:
    hardware_type: str = "FLASHPOINT_8000_HARDWARE"
    tool_visibility_threshold: float = 0.8
    sample_rate_hz: float = 500.0
    nominal_period_sec: float = 0.002
    ptp_enabled: bool = False


@dataclass(frozen=True)
class OlsPoseSample:
    timestamp: float
    hardware_timestamp: float
    latency_msec: float
    unique_id: int
    tool_type_id: int
    quality: float
    quat_angle_deg: float
    quat_axis: Tuple[float, float, float]
    euler_rxyzr_deg: Tuple[float, float, float]
    trans_mm: Tuple[float, float, float]
    tip_mm: Tuple[float, float, float]
    rot_raw_3x3: Tuple[
        Tuple[float, float, float],
        Tuple[float, float, float],
        Tuple[float, float, float],
    ]
    tcp_error_mm: float
    num_used_fiducials: int
    button_state: int
    is_battery_low: int
    has_broken_leds: int


BLUNT_PROBE_SPEC = OlsToolSpec(
    unique_id=8110800,
    model_number="110800",
    name="MakoBluntProbe",
    instrument_name="mako_blunt_probe",
    tool_type="FP8000_PASSIVE",
    tool_type_id=3,
    expected_fiducials=3,
    min_visible_fiducials=3,
    fiducial_radius_mm=5.75,
    max_fiducial_angle_deg=49.0,
    tip_offset_mm=(-13.26, 0.0, -170.10),
    ros_frame_id="blunt_tracker_frame",
)

FEMUR_TRACKER_SPEC = OlsToolSpec(
    unique_id=8112210,
    model_number="112210",
    name="MakoFemurTracker",
    instrument_name="mako_femur_tracker",
    tool_type="FP8000_PASSIVE",
    tool_type_id=3,
    expected_fiducials=4,
    min_visible_fiducials=4,
    fiducial_radius_mm=5.75,
    max_fiducial_angle_deg=49.0,
    tip_offset_mm=(0.0, 0.0, 0.0),
    ros_frame_id="femur_tracker_frame",
)

OLS_TOOL_REGISTRY: Dict[int, OlsToolSpec] = {
    BLUNT_PROBE_SPEC.unique_id: BLUNT_PROBE_SPEC,
    FEMUR_TRACKER_SPEC.unique_id: FEMUR_TRACKER_SPEC,
}


def compute_tip_in_camera_mm(
    trans_mm: Sequence[float],
    rot_raw_3x3: Sequence[Sequence[float]],
    tip_offset_mm: Sequence[float],
) -> Tuple[float, float, float]:
    t_cam = np.asarray(trans_mm, dtype=np.float64)
    r_raw = np.asarray(rot_raw_3x3, dtype=np.float64)
    p_local = np.asarray(tip_offset_mm, dtype=np.float64)
    p_cam = t_cam + (r_raw.T @ p_local)
    return (float(p_cam[0]), float(p_cam[1]), float(p_cam[2]))


def load_femur_registration_matrix(
    json_path: str | Path,
    use_final: bool = True,
) -> np.ndarray:
    import re
    raw_txt = re.sub(r",\s*([}\]])", r"\1", Path(json_path).read_text(encoding="utf-8"))
    data = json.loads(raw_txt)
    key = "final_registration_transform" if use_final else "initial_registration_transform"
    raw_16 = np.asarray(data["femur"][key], dtype=np.float64)
    if raw_16.shape != (16,):
        raise ValueError(f"Expected 16 elements in {key}, got {raw_16.shape}")
    return raw_16.reshape(4, 4).T


def parse_pose_log_line(header_cols: Sequence[str], line: str) -> OlsPoseSample:
    parts = line.strip().split()
    if len(parts) != len(header_cols):
        raise ValueError(
            f"Column count mismatch: expected {len(header_cols)}, got {len(parts)}"
        )
    row: Mapping[str, float] = {
        col: float(val) for col, val in zip(header_cols, parts)
    }
    rot_raw = (
        (row["transposed_rot_row0_col0"], row["rot_0_1"], row["rot_0_2"]),
        (row["rot_1_0"], row["rot_1_1"], row["rot_1_2"]),
        (row["rot_2_0"], row["rot_2_1"], row["rot_2_2"]),
    )
    return OlsPoseSample(
        timestamp=row["timestamp"],
        hardware_timestamp=row["hardware_timestamp"],
        latency_msec=row["latency_msec"],
        unique_id=int(round(row["unique_id"])),
        tool_type_id=int(round(row["tool_type_id"])),
        quality=row["quality"],
        quat_angle_deg=row["quat_angle_deg"],
        quat_axis=(row["quat_axis_x"], row["quat_axis_y"], row["quat_axis_z"]),
        euler_rxyzr_deg=(
            row["eul_rot_RXYZr_x"],
            row["eul_rot_RXYZr_y"],
            row["eul_rot_RXYZr_z"],
        ),
        trans_mm=(row["trans_x_mm"], row["trans_y_mm"], row["trans_z_mm"]),
        tip_mm=(row["tip_x_mm"], row["tip_y_mm"], row["tip_z_mm"]),
        rot_raw_3x3=rot_raw,
        tcp_error_mm=row["tcp_error_mm"],
        num_used_fiducials=int(round(row["num_used_fiducials"])),
        button_state=int(round(row["button_state"])),
        is_battery_low=int(round(row["is_battery_low"])),
        has_broken_leds=int(round(row["has_broken_leds"])),
    )


def is_valid_rotation_matrix(rot_3x3: Sequence[Sequence[float]], tol: float = 1e-3) -> bool:
    r = np.asarray(rot_3x3, dtype=np.float64)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        return False
    orth_err = np.linalg.norm((r.T @ r) - np.eye(3), ord="fro")
    det_val = float(np.linalg.det(r))
    return bool(orth_err <= tol and math.isclose(det_val, 1.0, abs_tol=tol))
