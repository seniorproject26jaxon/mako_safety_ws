
"""Initial FP8000 pose-log parser and probe-tip validation."""

import math
import re
from pathlib import Path
from scipy.spatial.transform import Rotation

PROBE_ID = 8110800
FEMUR_ID = 8112210
PROBE_TIP_OFFSET_MM = (-13.26, 0.0, -170.10)

# Initial parser for known-good samples. Full-dataset validation comes next.
NUMBER = re.compile(r"[+-]?(?:\d+\.\d+|\d+)(?:[eE][+-]?\d+)?")


def parse_pose_line(line):
    """Extract the fixed leading fields and nine rotation values."""
    fields = line.split()

    if len(fields) < 28:
        return None

    try:
        timestamp = float(fields[0])
        tool_id = int(fields[3])
        quality = float(fields[5])
        translation = tuple(float(x) for x in fields[13:16])
        tip = tuple(float(x) for x in fields[16:19])
        rotation = [float(x) for x in fields[19:28]]
    except ValueError:
        return None

    if tool_id not in (PROBE_ID, FEMUR_ID) or quality != 1.0:
        return None

    return {
        "timestamp": timestamp,
        "tool_id": tool_id,
        "translation_mm": translation,
        "tip_mm": tip,
        "rotation": rotation,
    }

def validate_rotation(pose, tolerance=1e-3):
    """Check whether the logged 3x3 matrix is a valid rotation."""
    r = pose["rotation"]

    if len(r) != 9 or not all(math.isfinite(v) for v in r):
        return False

    rows = [r[0:3], r[3:6], r[6:9]]

    for i in range(3):
        for j in range(3):
            dot = sum(rows[i][k] * rows[j][k] for k in range(3))
            expected = 1.0 if i == j else 0.0

            if abs(dot - expected) > tolerance:
                return False

    determinant = (
        r[0] * (r[4] * r[8] - r[5] * r[7])
        - r[1] * (r[3] * r[8] - r[5] * r[6])
        + r[2] * (r[3] * r[7] - r[4] * r[6])
    )

    return abs(determinant - 1.0) <= tolerance

def fp8000_quaternion(pose):
    """Convert an FP8000 logged rotation to a ROS quaternion."""

    r = pose['rotation']

    # The FP8000 log stores the transpose of the rotation
    # needed to transform local tracker coordinates into
    # camera coordinates.
    rotation_matrix = [
        [r[0], r[3], r[6]],
        [r[1], r[4], r[7]],
        [r[2], r[5], r[8]],
    ]

    quaternion = Rotation.from_matrix(rotation_matrix).as_quat()

    # SciPy and ROS both use quaternion order (x, y, z, w).
    return tuple(float(value) for value in quaternion)

def calculate_probe_tip(pose):
    """Apply the transposed logged rotation to the local tip offset."""
    r = pose["rotation"]
    x, y, z = PROBE_TIP_OFFSET_MM
    tx, ty, tz = pose["translation_mm"]

    return (
        tx + r[0] * x + r[3] * y + r[6] * z,
        ty + r[1] * x + r[4] * y + r[7] * z,
        tz + r[2] * x + r[5] * y + r[8] * z,
    )


def validate_probe_tip(pose, tolerance_mm=0.01):
    calculated = calculate_probe_tip(pose)
    recorded = pose["tip_mm"]
    error = math.dist(calculated, recorded)
    return error <= tolerance_mm, error, calculated


def find_pose(log_path, timestamp, tool_id):
    with Path(log_path).open(encoding="utf-8", errors="replace") as log:
        next(log)
        for line in log:
            if not line.startswith(timestamp):
                continue
            pose = parse_pose_line(line)
            if pose and pose["tool_id"] == tool_id:
                return pose
    return None
