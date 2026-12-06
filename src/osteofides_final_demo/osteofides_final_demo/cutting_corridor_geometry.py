"""Experimental 3D cutting-corridor geometry.

Prototype research only. Not a validated surgical boundary.
"""

import numpy as np


def signed_box_clearance_mm(point, center, half_extents, rotation=None):
    """Return signed clearance to an oriented 3D rectangular prism.

    Positive: inside the box.
    Zero: on the boundary.
    Negative: outside the box.

    All positions and dimensions are in millimeters.
    Rotation maps corridor-local coordinates into mesh coordinates.
    """
    point = np.asarray(point, dtype=float)
    center = np.asarray(center, dtype=float)
    half_extents = np.asarray(half_extents, dtype=float)

    if point.shape != (3,) or center.shape != (3,):
        raise ValueError("Point and center must have shape (3,).")

    if half_extents.shape != (3,):
        raise ValueError("Half-extents must have shape (3,).")

    if not (
        np.all(np.isfinite(point))
        and np.all(np.isfinite(center))
        and np.all(np.isfinite(half_extents))
    ):
        raise ValueError("Corridor geometry must be finite.")

    if np.any(half_extents <= 0):
        raise ValueError("Half-extents must be positive.")

    if rotation is None:
        rotation = np.eye(3)
    else:
        rotation = np.asarray(rotation, dtype=float)

        if rotation.shape != (3, 3):
            raise ValueError("Rotation must have shape (3, 3).")

        if not np.all(np.isfinite(rotation)):
            raise ValueError("Rotation must be finite.")

        if not np.allclose(
            rotation.T @ rotation, np.eye(3), atol=1e-6
        ) or not np.isclose(
            np.linalg.det(rotation), 1.0, atol=1e-6
        ):
            raise ValueError("Rotation must be a proper 3D rotation.")

    local_point = rotation.T @ (point - center)

    face_clearances = half_extents - np.abs(local_point)

    if np.all(face_clearances >= 0):
        return float(np.min(face_clearances))

    outside_offsets = np.maximum(-face_clearances, 0.0)
    return -float(np.linalg.norm(outside_offsets))
