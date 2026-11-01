import numpy as np

def closest_point_on_segment(point, start, end):
    """Return the closest point on a 3D line segment."""

    segment = end - start
    point_from_start = point - start

    segment_length_squared = np.dot(segment, segment)

    if segment_length_squared == 0:
        return start.copy()

    t = np.dot(point_from_start, segment) / segment_length_squared
    t = np.clip(t, 0.0, 1.0)

    return start + t * segment

def calculate_path_deviation(observed_point, planned_path):
    """Return the closest path point and deviation in path coordinate units."""

    observed_point = np.asarray(observed_point, dtype=float)
    planned_path = np.asarray(planned_path, dtype=float)

    if observed_point.shape != (3,):
        raise ValueError("Observed point must contain three coordinates.")

    if planned_path.ndim != 2 or planned_path.shape[1] != 3:
        raise ValueError("Planned path must have shape (N, 3).")

    if len(planned_path) < 2:
        raise ValueError("Planned path must contain at least two points.")

    if not np.all(np.isfinite(observed_point)):
        raise ValueError("Observed point contains invalid coordinates.")

    if not np.all(np.isfinite(planned_path)):
        raise ValueError("Planned path contains invalid coordinates.")

    minimum_deviation = np.inf
    closest_path_point = None

    for i in range(len(planned_path) - 1):
        candidate_point = closest_point_on_segment(
            observed_point,
            planned_path[i],
            planned_path[i + 1]
        )

        deviation = np.linalg.norm(observed_point - candidate_point)

        if deviation < minimum_deviation:
            minimum_deviation = deviation
            closest_path_point = candidate_point

    return closest_path_point, minimum_deviation

def classify_safety_state(deviation_mm, warning_threshold_mm, halt_threshold_mm):
    """Classify geometric deviation using provisional safety thresholds."""

    if deviation_mm >= halt_threshold_mm:
        return 'HALT'
    elif deviation_mm >= warning_threshold_mm:
        return 'WARNING'
    else:
        return 'NOMINAL'
