import numpy as np
from numpy.testing import assert_allclose
import pytest
from scipy.spatial.transform import Rotation

from geometric_estimation.models.rigid_body import simulate_rigid_body


R0 = Rotation.from_rotvec([.23, -.19, .14]).as_matrix()


def free(inertia, w, intervals=30, substeps=10):
    zero = np.zeros((intervals, 3))
    return simulate_rigid_body(inertia, R0, w, zero, zero, [0, 0, 0], .05, substeps)


@pytest.mark.parametrize("speed", [-1.2, 0., .7])
def test_principal_axis_all_states(speed):
    j = np.array([[2.5, -.5, 0], [-.5, 2.5, 0], [0, 0, 3.5]])
    w = speed * np.array([1., 1., 0.]) / np.sqrt(2)
    path = free(j, w)
    expected = R0 @ Rotation.from_rotvec(path.time_s[:, None] * w).as_matrix()
    assert_allclose(path.rotation_b_to_i, expected, rtol=0, atol=7e-14)
    assert_allclose(path.rate_body_rad_s - w, 0, rtol=0, atol=2e-14)


def test_acceleration_at_input_boundaries_and_external_torque_after_saturation():
    command = [[3, 0, 0], [-5, 0, 0], [0, 0, 0]]
    disturbance = [[1, 0, 0], [1, 0, 0], [-2, 0, 0]]
    path = simulate_rigid_body(np.diag([2, 3, 4]), R0, [0, 0, 0], command,
                               disturbance, [2, 1, 1], .5, 4)
    assert_allclose(path.input_time_s, [0, .5, 1.], atol=0, rtol=0)
    assert_allclose(path.time_s, np.arange(13)/8, atol=0, rtol=0)
    assert_allclose(path.applied_body_nm[:, 0], [2, -2, 0], atol=0, rtol=0)
    # Analytic integral of each constant acceleration from its left endpoint.
    angle = np.zeros(13)
    speed = np.zeros(13)
    for k, acceleration in enumerate([1.5, -.5, -1.]):
        start = 4 * k
        elapsed = np.arange(1, 5) / 8
        later = slice(start + 1, start + 5)
        speed[later] = speed[start] + elapsed * acceleration
        angle[later] = angle[start] + elapsed * speed[start] + .5 * elapsed**2 * acceleration
    expected = R0 @ Rotation.from_rotvec(angle[:, None] * [1., 0., 0.]).as_matrix()
    assert_allclose(path.rotation_b_to_i, expected, atol=3e-15, rtol=0)
    assert_allclose(path.rate_body_rad_s, speed[:, None] * [1., 0., 0.], atol=1e-15, rtol=0)


def test_torque_free_asymmetric_body_conserves_inertial_momentum_and_energy():
    j = np.array([[2., .3, 0], [.3, 2.4, .1], [0, .1, 3.1]])
    path = free(j, [.7, -.5, .9], intervals=120, substeps=50)
    r, w = path.rotation_b_to_i, path.rate_body_rad_s
    body_momentum = w @ j.T
    inertial_momentum = (r @ body_momentum[:, :, None])[:, :, 0]
    energy = .5 * (w * body_momentum).sum(axis=1)
    assert np.linalg.norm(body_momentum[-1] - body_momentum[0]) > .5
    assert np.linalg.norm(inertial_momentum - inertial_momentum[0], axis=1).max() < 2e-6
    assert np.max(np.abs(energy - energy[0])) < 3e-7
    assert np.max(np.linalg.norm(r.transpose(0, 2, 1) @ r - np.eye(3), axis=(1, 2))) < 1e-12
    assert np.max(np.abs(np.linalg.det(r) - 1)) < 1e-12


def test_torque_free_symmetric_top_precession_has_correct_sign_and_rate():
    path = free(np.diag([2., 2., 3.]), [.7, 0, -.6], intervals=100, substeps=25)
    phase = -.3 * path.time_s
    expected = np.column_stack((.7 * np.cos(phase), .7 * np.sin(phase), np.full_like(phase, -.6)))
    assert_allclose(path.rate_body_rad_s, expected, atol=1e-7, rtol=0)


@pytest.mark.parametrize("field,value", [
    ("inertia", [[1, .1, 0], [0, 1, 0], [0, 0, 1]]),
    ("inertia", np.diag([1, 0, 1])), ("initial_rotation", np.diag([-1, 1, 1])),
    ("initial_rate", [0, np.inf, 0]), ("commands", []), ("disturbances", [[1, 2]]),
    ("axis_limits", [-1, 0, 1]), ("control_period_s", 0), ("substeps", True),
    ("substeps", 1.5), ("substeps", 0)])
def test_invalid_plant_inputs(field, value):
    args = dict(inertia=np.eye(3), initial_rotation=R0, initial_rate=np.zeros(3),
                commands=np.zeros((1, 3)), disturbances=np.zeros((1, 3)), axis_limits=np.ones(3),
                control_period_s=.05, substeps=2)
    args[field] = value
    with pytest.raises(ValueError):
        simulate_rigid_body(**args)
