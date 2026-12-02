from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Optional

from mako_safety_core.ols_reference_contract import (
    OLS_TOOL_REGISTRY,
    OlsLocalizationSettings,
    OlsPoseSample,
    OlsToolSpec,
    compute_tip_in_camera_mm,
    is_valid_rotation_matrix,
)


@dataclass(frozen=True)
class ValidityConfig:
    max_age_sec: float = 0.25
    max_future_skew_sec: float = 0.05
    allow_zero_stamp: bool = False
    max_abs_coord_m: float = 10.0
    min_quality: float = OlsLocalizationSettings.tool_visibility_threshold
    max_latency_msec: float = 20.0
    max_tcp_error_mm: float = 1.0
    max_tip_consistency_err_mm: float = 0.05
    max_pair_dt_sec: float = 0.001


@dataclass(frozen=True)
class ValidityResult:
    is_valid: bool
    reason: str
    age_sec: Optional[float] = None
    unique_id: Optional[int] = None


def stamp_to_sec(sec: int, nanosec: int) -> float:
    return float(sec) + float(nanosec) * 1e-9


def is_finite_point(x: float, y: float, z: float, max_abs_coord_m: float = 10.0) -> bool:
    for val in (x, y, z):
        if not isinstance(val, (int, float)) or isinstance(val, bool):
            return False
        if not math.isfinite(val) or abs(val) > max_abs_coord_m:
            return False
    return True


def evaluate_ols_sample(
    sample: OlsPoseSample,
    config: ValidityConfig = ValidityConfig(),
    tool_registry: Mapping[int, OlsToolSpec] = OLS_TOOL_REGISTRY,
) -> ValidityResult:
    spec = tool_registry.get(sample.unique_id)
    if spec is None:
        return ValidityResult(False, f"unknown_tracker_id_{sample.unique_id}", None, sample.unique_id)
    if sample.tool_type_id != spec.tool_type_id:
        return ValidityResult(False, "tool_type_id_mismatch", None, sample.unique_id)
    if sample.has_broken_leds != 0:
        return ValidityResult(False, "broken_leds_fault", None, sample.unique_id)
    if not math.isfinite(sample.timestamp) or sample.timestamp <= 0.0:
        return ValidityResult(False, "invalid_application_timestamp", None, sample.unique_id)
    if not math.isfinite(sample.latency_msec) or not (0.0 <= sample.latency_msec <= config.max_latency_msec):
        return ValidityResult(False, "latency_out_of_bounds", None, sample.unique_id)
    if not math.isfinite(sample.quality) or sample.quality < config.min_quality:
        return ValidityResult(False, "low_tracking_quality", None, sample.unique_id)
    if sample.num_used_fiducials < spec.min_visible_fiducials:
        return ValidityResult(False, "insufficient_visible_fiducials", None, sample.unique_id)

    tx_m, ty_m, tz_m = (c * 0.001 for c in sample.trans_mm)
    tip_x_m, tip_y_m, tip_z_m = (c * 0.001 for c in sample.tip_mm)
    if not is_finite_point(tx_m, ty_m, tz_m, config.max_abs_coord_m):
        return ValidityResult(False, "trans_out_of_bounds", None, sample.unique_id)
    if not is_finite_point(tip_x_m, tip_y_m, tip_z_m, config.max_abs_coord_m):
        return ValidityResult(False, "tip_out_of_bounds", None, sample.unique_id)
    if sample.trans_mm == (0.0, 0.0, 0.0):
        return ValidityResult(False, "zero_translation_unlocalized", None, sample.unique_id)
    if not is_valid_rotation_matrix(sample.rot_raw_3x3):
        return ValidityResult(False, "invalid_rotation_matrix", None, sample.unique_id)
    if not math.isfinite(sample.tcp_error_mm) or not (0.0 <= sample.tcp_error_mm <= config.max_tcp_error_mm):
        return ValidityResult(False, "tcp_error_exceeded", None, sample.unique_id)

    expected_tip_mm = compute_tip_in_camera_mm(sample.trans_mm, sample.rot_raw_3x3, spec.tip_offset_mm)
    if math.dist(sample.tip_mm, expected_tip_mm) > config.max_tip_consistency_err_mm:
        return ValidityResult(False, "tip_offset_kinematic_mismatch", None, sample.unique_id)

    return ValidityResult(True, "valid_ols_sample", sample.latency_msec * 0.001, sample.unique_id)


def evaluate_simultaneous_pair(
    blunt_sample: OlsPoseSample,
    femur_sample: OlsPoseSample,
    config: ValidityConfig = ValidityConfig(),
) -> ValidityResult:
    res_b = evaluate_ols_sample(blunt_sample, config=config)
    if not res_b.is_valid:
        return ValidityResult(False, f"blunt:{res_b.reason}", None, blunt_sample.unique_id)
    res_f = evaluate_ols_sample(femur_sample, config=config)
    if not res_f.is_valid:
        return ValidityResult(False, f"femur:{res_f.reason}", None, femur_sample.unique_id)
    dt_sec = abs(blunt_sample.timestamp - femur_sample.timestamp)
    if dt_sec > config.max_pair_dt_sec:
        return ValidityResult(False, "pair_timestamp_skew", dt_sec, None)
    return ValidityResult(True, "valid_simultaneous_pair", dt_sec, None)


def evaluate_measurement_validity(
    x: float,
    y: float,
    z: float,
    stamp_sec_val: float,
    now_sec_val: float,
    config: ValidityConfig = ValidityConfig(),
    scale_to_meters: float = 1.0,
) -> ValidityResult:
    if (
        not math.isfinite(stamp_sec_val)
        or not math.isfinite(now_sec_val)
        or not math.isfinite(scale_to_meters)
        or scale_to_meters <= 0.0
    ):
        return ValidityResult(False, "non_finite_timestamp_or_scale", None, None)

    if not is_finite_point(x * scale_to_meters, y * scale_to_meters, z * scale_to_meters, config.max_abs_coord_m):
        return ValidityResult(False, "invalid_or_out_of_bounds_point", None, None)

    if stamp_sec_val == 0.0:
        if config.allow_zero_stamp:
            return ValidityResult(True, "zero_stamp_allowed", 0.0, None)
        return ValidityResult(False, "missing_zero_stamp", None, None)

    age_sec = now_sec_val - stamp_sec_val
    if age_sec < -config.max_future_skew_sec:
        return ValidityResult(False, "future_timestamp_skew", age_sec, None)
    if age_sec > config.max_age_sec:
        return ValidityResult(False, "stale_measurement", age_sec, None)

    return ValidityResult(True, "valid", age_sec, None)
