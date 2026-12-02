from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple


@dataclass(frozen=True)
class GeometricDeviationPolicy:
    """Thresholds in millimeters for 3D geometric deviation evaluation."""

    warning_dist_mm: float = 3.0
    halt_dist_mm: float = 5.0


@dataclass(frozen=True)
class GeometricDeviationResult:
    """Output of a 3D point-to-reference geometric deviation check."""

    valid: bool
    state: str  # "NORMAL", "WARNING", "HALT", or "INVALID"
    reason: str
    deviation_mm: float
    margin_to_halt_mm: float
    risk_scalar: float


def evaluate_3d_deviation(
    point_mm: Tuple[float, float, float],
    ref_point_mm: Tuple[float, float, float],
    policy: GeometricDeviationPolicy = GeometricDeviationPolicy(),
) -> GeometricDeviationResult:
    """Evaluate 3D Euclidean deviation between a tracked point and a reference point (in mm)."""
    if len(point_mm) != 3 or len(ref_point_mm) != 3:
        return GeometricDeviationResult(
            valid=False,
            state="INVALID",
            reason="INVALID_DIMENSION",
            deviation_mm=math.nan,
            margin_to_halt_mm=math.nan,
            risk_scalar=math.nan,
        )

    if not (
        all(math.isfinite(float(v)) for v in point_mm)
        and all(math.isfinite(float(v)) for v in ref_point_mm)
    ):
        return GeometricDeviationResult(
            valid=False,
            state="INVALID",
            reason="NONFINITE_COORDINATE",
            deviation_mm=math.nan,
            margin_to_halt_mm=math.nan,
            risk_scalar=math.nan,
        )

    if (
        not math.isfinite(policy.warning_dist_mm)
        or not math.isfinite(policy.halt_dist_mm)
        or policy.warning_dist_mm < 0.0
        or policy.halt_dist_mm <= 0.0
        or policy.warning_dist_mm > policy.halt_dist_mm
    ):
        return GeometricDeviationResult(
            valid=False,
            state="INVALID",
            reason="INVALID_POLICY",
            deviation_mm=math.nan,
            margin_to_halt_mm=math.nan,
            risk_scalar=math.nan,
        )

    dx = float(point_mm[0]) - float(ref_point_mm[0])
    dy = float(point_mm[1]) - float(ref_point_mm[1])
    dz = float(point_mm[2]) - float(ref_point_mm[2])
    deviation_mm = math.sqrt(dx * dx + dy * dy + dz * dz)

    if deviation_mm >= policy.halt_dist_mm:
        state = "HALT"
    elif deviation_mm >= policy.warning_dist_mm:
        state = "WARNING"
    else:
        state = "NORMAL"

    return GeometricDeviationResult(
        valid=True,
        state=state,
        reason="NONE",
        deviation_mm=deviation_mm,
        margin_to_halt_mm=deviation_mm - policy.halt_dist_mm,
        risk_scalar=deviation_mm / policy.halt_dist_mm,
    )
