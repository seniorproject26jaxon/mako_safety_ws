import sys
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, 'src/mako_hardware_bridge')

from mako_hardware_bridge.fp8000_log_parser import (
    fp8000_quaternion,
    PROBE_TIP_OFFSET_MM,
)

probe = {
    'translation_mm': (-204.054925, 14.161777, -752.615030),
    'tip_mm': (-63.083955, -41.123137, -831.231832),
    'rotation': [
        0.344101, -0.190229, 0.919460,
        0.386758, 0.921043, 0.045815,
        -0.855578, 0.339843, 0.390504,
    ],
}

quaternion = fp8000_quaternion(probe)

logged_matrix = np.array(probe['rotation']).reshape(3, 3)
expected_matrix = logged_matrix.T
reconstructed_matrix = Rotation.from_quat(quaternion).as_matrix()

calculated_tip = (
    np.array(probe['translation_mm'])
    + reconstructed_matrix @ np.array(PROBE_TIP_OFFSET_MM)
)

matrix_error = np.max(
    np.abs(reconstructed_matrix - expected_matrix)
)

tip_error = np.linalg.norm(
    calculated_tip - np.array(probe['tip_mm'])
)

print('Quaternion (x, y, z, w):', quaternion)
print('Maximum matrix error:', matrix_error)
print('Probe-tip reconstruction error (mm):', tip_error)

assert matrix_error < 1e-5
assert tip_error < 0.01

print('PASS: FP8000 quaternion conversion validated')