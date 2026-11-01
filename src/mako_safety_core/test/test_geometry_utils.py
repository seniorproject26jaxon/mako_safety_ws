import numpy as np
import pytest

from mako_safety_core.geometry_utils import (
    calculate_path_deviation,
    classify_safety_state,
)


def test_point_on_path():
    planned_path = np.array([
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ])

    observed_point = np.array([0.5, 0.0, 0.0])

    closest_point, deviation = calculate_path_deviation(
        observed_point, planned_path
    )

    np.testing.assert_allclose(closest_point, observed_point)
    assert np.isclose(deviation, 0.0)

def test_point_offset_from_path():
    planned_path = np.array([
	[0.0, 0.0, 0.0],
	[1.0, 0.0, 0.0],
    ])

    observed_point = np.array([0.5, 0.00075, 0.0])

    closest_point, deviation = calculate_path_deviation(
	observed_point, planned_path
    )

    np.testing.assert_allclose(closest_point, [0.5, 0.0, 0.0])
    assert np.isclose(deviation, 0.00075)

def test_point_beyond_path_endpoint():
    planned_path = np.array([
	[0.0, 0.0, 0.0],
	[1.0, 0.0, 0.0],
    ])

    observed_point = np.array([1.2, 0.0, 0.0])

    closest_point, deviation = calculate_path_deviation(
	observed_point, planned_path
    )

    np.testing.assert_allclose(closest_point, [1.0, 0.0, 0.0])
    assert np.isclose(deviation, 0.2)

def test_multiple_path_segments():
    planned_path = np.array([
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
    ])

    observed_point = np.array([1.2, 0.5, 0.0])

    closest_point, deviation = calculate_path_deviation(
        observed_point, planned_path
    )

    np.testing.assert_allclose(closest_point, [1.0, 0.5, 0.0])
    assert np.isclose(deviation, 0.2)

def test_zero_length_segment():
    planned_path = np.array([
        [0.0, 0.0, 0.0],
	[0.0, 0.0, 0.0],
    ])

    observed_point = np.array([0.0, 0.3, 0.4])

    closest_point, deviation = calculate_path_deviation(
	observed_point, planned_path
    )

    np.testing.assert_allclose(closest_point, [0.0, 0.0, 0.0])
    assert np.isclose(deviation, 0.5)

@pytest.mark.parametrize(
    "observed_point, planned_path",
    [
        ([0.0, 0.0], [[0, 0, 0], [1, 0, 0]]),
        ([0.0, 0.0, 0.0], [[0, 0, 0]]),
        ([np.nan, 0.0, 0.0], [[0, 0, 0], [1, 0, 0]]),
        ([0.0, 0.0, 0.0], [[0, 0, 0], [np.inf, 0, 0]]),
    ],
)
def test_invalid_geometry_inputs(observed_point, planned_path):
    with pytest.raises(ValueError):
        calculate_path_deviation(observed_point, planned_path)

@pytest.mark.parametrize(
    "deviation_mm, expected_state",
    [
        (0.000, "NOMINAL"),
        (0.250, "NOMINAL"),
        (0.499, "NOMINAL"),
        (0.500, "WARNING"),
        (0.750, "WARNING"),
        (0.999, "WARNING"),
        (1.000, "HALT"),
        (1.500, "HALT"),
    ],
)
def test_safety_state_classification(deviation_mm, expected_state):
    result = classify_safety_state(
        deviation_mm,
        warning_threshold_mm=0.5,
        halt_threshold_mm=1.0,
    )

    assert result == expected_state
