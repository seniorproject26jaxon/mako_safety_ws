"""Deterministic four-state constraint evaluation.

Prototype logic only; not validated for surgical authorization.
"""


def evaluate_constraints(evidence_valid, hard_checks, warning_checks):
    """
    Checks are dictionaries mapping rule names to:
      True  = violation or warning condition active
      False = condition evaluated and inactive
      None  = condition could not be evaluated

    Returns (state, triggering_reasons).
    """
    if not evidence_valid:
        return "INVALID", ["required_evidence_invalid"]

    checks = {**hard_checks, **warning_checks}

    if not hard_checks:
        return "INVALID", ["no_hard_constraints_configured"]

    unavailable = [name for name, value in checks.items() if value is None]
    if unavailable:
        return "INVALID", unavailable

    violations = [
        name for name, active in hard_checks.items() if active
    ]
    if violations:
        return "UNSAFE", violations

    warnings = [
        name for name, active in warning_checks.items() if active
    ]
    if warnings:
        return "WARNING", warnings

    return "PERMITTED", []
