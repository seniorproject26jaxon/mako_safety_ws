from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal

from mako_safety_core.geometric_deviator import GeometricDeviationResult

SafetyState = Literal["NORMAL", "WARNING", "HALT", "INVALID"]
CommandAction = Literal["ALLOW", "CAUTION", "STOP", "SAFE_HOLD"]

VALID_STATES = ("NORMAL", "WARNING", "HALT", "INVALID")


@dataclass(frozen=True)
class DeterministicSafetyPolicy:
    """Deterministic transition and fault-handling policy."""

    latch_halt: bool = True
    clear_halt_max_dev_mm: float = 1.5
    required_clear_samples: int = 3
    invalid_holds_halt: bool = True


@dataclass(frozen=True)
class DeterministicSafetyState:
    """Persistent deterministic state carried across evaluation steps."""

    state: SafetyState = "NORMAL"
    halt_latched: bool = False
    clear_streak: int = 0
    last_reason: str = "INITIALIZED"


@dataclass(frozen=True)
class DeterministicDecision:
    """Deterministic output for a single safety evaluation step."""

    state: SafetyState
    previous_state: SafetyState
    changed: bool
    halt_latched: bool
    clear_streak: int
    action: CommandAction
    reason: str
    next_state_holder: DeterministicSafetyState


def _action_for_state(state: SafetyState) -> CommandAction:
    if state == "NORMAL":
        return "ALLOW"
    if state == "WARNING":
        return "CAUTION"
    if state == "HALT":
        return "STOP"
    return "SAFE_HOLD"


def step_deterministic_safety(
    prev: DeterministicSafetyState,
    deviation: GeometricDeviationResult,
    measurement_valid: bool = True,
    policy: DeterministicSafetyPolicy = DeterministicSafetyPolicy(),
    reset_halt: bool = False,
) -> DeterministicDecision:
    """Compute the next safety state deterministically from prior state and current inputs."""
    prev_state: SafetyState = prev.state if prev.state in VALID_STATES else "INVALID"
    latched = bool(prev.halt_latched)
    streak = max(0, int(prev.clear_streak))

    if reset_halt:
        latched = False
        streak = 0

    bad_input = (
        not measurement_valid
        or not deviation.valid
        or deviation.state == "INVALID"
        or not math.isfinite(deviation.deviation_mm)
    )

    if bad_input:
        streak = 0
        if latched and policy.invalid_holds_halt:
            next_state: SafetyState = "HALT"
            reason = f"INVALID_INPUT_HELD_LATCH:{deviation.reason}"
        else:
            next_state = "INVALID"
            reason = f"INVALID_INPUT:{deviation.reason}"

        holder = DeterministicSafetyState(
            state=next_state,
            halt_latched=latched,
            clear_streak=streak,
            last_reason=reason,
        )
        return DeterministicDecision(
            state=next_state,
            previous_state=prev_state,
            changed=(next_state != prev_state),
            halt_latched=latched,
            clear_streak=streak,
            action=_action_for_state(next_state),
            reason=reason,
            next_state_holder=holder,
        )

    dev_mm = float(deviation.deviation_mm)

    if deviation.state == "HALT":
        if policy.latch_halt:
            latched = True
        streak = 0
        next_state = "HALT"
        reason = "HALT_THRESHOLD_REACHED"
    elif latched:
        if dev_mm <= policy.clear_halt_max_dev_mm:
            streak += 1
            if streak >= max(1, int(policy.required_clear_samples)):
                latched = False
                streak = 0
                next_state = "WARNING" if deviation.state == "WARNING" else "NORMAL"
                reason = "HALT_LATCH_CLEARED_AFTER_RECOVERY"
            else:
                next_state = "HALT"
                reason = f"HALT_LATCH_RECOVERING_{streak}/{max(1, int(policy.required_clear_samples))}"
        else:
            streak = 0
            next_state = "HALT"
            reason = "HALT_LATCH_ACTIVE_ABOVE_CLEAR_BAND"
    else:
        streak = 0
        if deviation.state == "WARNING":
            next_state = "WARNING"
            reason = "WARNING_THRESHOLD_REACHED"
        else:
            next_state = "NORMAL"
            reason = "WITHIN_NORMAL_BOUND"

    holder = DeterministicSafetyState(
        state=next_state,
        halt_latched=latched,
        clear_streak=streak,
        last_reason=reason,
    )
    return DeterministicDecision(
        state=next_state,
        previous_state=prev_state,
        changed=(next_state != prev_state),
        halt_latched=latched,
        clear_streak=streak,
        action=_action_for_state(next_state),
        reason=reason,
        next_state_holder=holder,
    )
