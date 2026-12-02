import numpy as np
import pytest
from numpy.testing import assert_allclose, assert_array_equal

from geometric_estimation.geometry.angles import wrap, wrapping_example
from geometric_estimation.models.torus import simulate


def test_cut_and_adjacent_float_values():
    x = np.array([-np.pi, np.nextafter(-np.pi, 0), np.nextafter(np.pi, 0)])
    assert_array_equal(wrap(x), x)
    assert wrap(np.pi) == -np.pi
    outside = wrap([np.nextafter(-np.pi, -np.inf), np.nextafter(np.pi, np.inf)])
    assert np.all((-np.pi <= outside) & (outside < np.pi))
    assert_allclose(np.exp(1j*outside), [-1, -1], atol=1e-15)


def test_wrapping_preserves_physical_angle_and_periodicity():
    rng = np.random.default_rng(100)
    x = rng.uniform(-100, 100, 5000)
    result = wrap(x)
    assert np.all((-np.pi <= result) & (result < np.pi))
    assert_array_equal(wrap(result), result)
    assert_allclose(np.exp(1j*result), np.exp(1j*x), atol=6e-15)
    assert_allclose(wrap(x+12*np.pi), result, atol=3e-14)


@pytest.mark.parametrize("eps", [1e-6, .1, .9, 1.5])
def test_counterexample_matches_proved_direction(eps):
    e = wrapping_example(eps)
    assert e["arithmetic_mean_rad"] == 0
    assert e["circular_mean_rad"] == -np.pi
    assert_allclose(e["resultant_length"], np.cos(eps), atol=3e-16)
    assert_allclose(e["mean_disagreement_rad"], np.pi, atol=1e-15)


@pytest.mark.parametrize("x", [np.nan, np.inf, -np.inf])
def test_reject_nonfinite_angles(x):
    with pytest.raises(ValueError):
        wrap(x)


def test_zero_noise_matches_closed_form_on_unit_circle():
    n, dt = 123, .1
    initial, v = np.array([3.1, -3.1]), np.array([.7, -1.2])
    theta, y = simulate(initial, np.tile(v, (n, 1)), np.zeros((n, 2)), np.zeros((n+1, 2)), dt)
    expected = np.exp(1j*(initial + np.arange(n+1)[:, None]*dt*v))
    assert_allclose(np.exp(1j*theta), expected, atol=4e-14)
    assert_array_equal(y, theta)


def test_noise_indexing_replay_and_representation_change():
    rng = np.random.default_rng(50)
    v, w, e = rng.normal(size=(10, 2)), rng.normal(size=(10, 2)), rng.normal(size=(11, 2))
    initial = np.array([3., -3.])
    theta, y = simulate(initial, v, w, e, .2)
    # Independent complex multiplicative identity, not a copy of the recurrence.
    multiplier = np.cumprod(np.exp(1j*(.2*v+w)), axis=0)
    assert_allclose(np.exp(1j*theta[1:]), np.exp(1j*initial)*multiplier, atol=3e-15)
    assert_allclose(np.exp(1j*y), np.exp(1j*theta)*np.exp(1j*e), atol=2e-15)
    assert_array_equal(simulate(initial, v, w, e, .2)[0], theta)
    shifted, shifted_y = simulate(initial+2*np.pi*np.array([3, -2]), v, w, e, .2)
    assert_allclose(np.exp(1j*shifted), np.exp(1j*theta), atol=5e-15)
    assert_allclose(np.exp(1j*shifted_y), np.exp(1j*y), atol=5e-15)


def test_single_state_and_invalid_shapes():
    theta, y = simulate([1, 2], np.empty((0, 2)), np.empty((0, 2)), [[.1, .2]], 1)
    assert_allclose(theta, [[1, 2]])
    assert_allclose(y, [[1.1, 2.2]])
    with pytest.raises(ValueError):
        simulate([0, 0], np.zeros((2, 2)), np.zeros((2, 2)), np.zeros((2, 2)), .1)
    with pytest.raises(ValueError):
        simulate([0, 0], np.zeros((2, 2)), np.zeros((2, 2)), np.zeros((3, 2)), 0)
