from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

from mako_safety_core.deterministic_safety_logic import SafetyState

InterventionMode = Literal[
    "NONE",
    "ADVISORY_THROTTLE",
    "HARD_STOP_INTERVENTION",
    "SAFE_HOLD_INTERVENTION",
]


@dataclass(frozen=True)
class InterventionPolicy:
    """Configurable mapping from safety state to system intervention parameters."""

    warning_speed_scale: float = 0.25
    halt_speed_scale: float = 0.0
    invalid_speed_scale: float = 0.0
    warning_requires_ack: bool = False
    halt_asserts_stop: bool = True
    invalid_asserts_stop: bool = True


@dataclass(frozen=True)
class InterventionProfile:
    """Concrete intervention specification produced for a given safety state."""

    state: SafetyState
    mode: InterventionMode
    speed_scale: float
    assert_stop: bool
    requires_ack: bool
    intervention_active: bool
    reason: str


def map_safety_to_intervention(
    state: SafetyState,
    halt_latched: bool = False,
    policy: InterventionPolicy = InterventionPolicy(),
) -> InterventionProfile:
    """Map a deterministic SafetyState into a concrete system intervention profile."""
    if state == "NORMAL":
        return InterventionProfile(
            state="NORMAL",
            mode="NONE",
            speed_scale=1.0,
            assert_stop=False,
            requires_ack=False,
            intervention_active=False,
            reason="NOMINAL_NO_INTERVENTION",
        )

    if state == "WARNING":
        warn_scale = max(0.0, min(1.0, float(policy.warning_speed_scale)))
        return InterventionProfile(
            state="WARNING",
            mode="ADVISORY_THROTTLE",
            speed_scale=warn_scale,
            assert_stop=False,
            requires_ack=bool(policy.warning_requires_ack),
            intervention_active=True,
            reason="PROXIMITY_WARNING_THROTTLE",
        )

    if state == "HALT":
        halt_scale = max(0.0, min(0.0, float(policy.halt_speed_scale)))
        latch_tag = "_LATCHED" if halt_latched else ""
        return InterventionProfile(
            state="HALT",
            mode="HARD_STOP_INTERVENTION",
            speed_scale=halt_scale,
            assert_stop=bool(policy.halt_asserts_stop),
            requires_ack=True,
            intervention_active=True,
            reason=f"HALT_INTERVENTION{latch_tag}",
        )

    inv_scale = max(0.0, min(0.0, float(policy.invalid_speed_scale)))
    return InterventionProfile(
        state="INVALID",
        mode="SAFE_HOLD_INTERVENTION",
        speed_scale=inv_scale,
        assert_stop=bool(policy.invalid_asserts_stop),
        requires_ack=True,
        intervention_active=True,
        reason="INVALID_MEASUREMENT_SAFE_HOLD",
    )
