import numpy as np
import pytest
from numpy.testing import assert_allclose, assert_array_equal
from geometric_estimation.geometry.angles import wrap
from geometric_estimation.filters.torus import (gain_and_covariance, predict, update,
                                                covariance_schedule, replay_batch)
from geometric_estimation.noise.moments import pair_covariance
from geometric_estimation.noise.circular import sample_von_mises_pair


@pytest.mark.parametrize("lam", [-.8, 0., .8])
def test_uniform_marginal_covariance_analytic(lam):
    c, audit = pair_covariance([0., 0.], lam)
    assert_allclose(c, [[np.pi**2/3, lam], [lam, np.pi**2/3]], rtol=0, atol=2e-13)
    assert audit["refinement_max_absolute_difference_rad2"] < 1e-12


def test_covariance_matches_independent_sample_and_has_correct_sign():
    c, audit = pair_covariance([4., 8.], .8)
    samples, _, _ = sample_von_mises_pair(np.random.default_rng(651), 100000, [4., 8.], .8)
    # Fixed conservative regression tolerances; not an estimated covariance input.
    assert_allclose(np.cov(samples, rowvar=False), c, atol=.006, rtol=0)
    assert c[0, 1] > 0
    negative, _ = pair_covariance([4., 8.], -.8)
    assert_allclose(np.diag(negative), np.diag(c), atol=1e-14)
    assert_allclose(negative[0, 1], -c[0, 1], atol=1e-14)
    assert audit["refinement_max_absolute_difference_rad2"] < 1e-10


def test_joseph_matches_independent_information_form_and_optimality_identity():
    p = np.array([[.4, .15], [.15, .3]])
    r = np.array([[.2, -.03], [-.03, .6]])
    gain, posterior, _ = gain_and_covariance(p, r)
    # Independent information-form identity is valid for this linear SPD problem.
    assert_allclose(posterior, np.linalg.inv(np.linalg.inv(p)+np.linalg.inv(r)), atol=1e-14)
    arbitrary = np.array([[.8, -.2], [.1, .2]])
    a = np.eye(2)-arbitrary
    actual = a@p@a.T+arbitrary@r@arbitrary.T
    difference = arbitrary-gain
    assert_allclose(actual-posterior, difference@(p+r)@difference.T, atol=1e-14)
    assert np.linalg.eigvalsh(actual-posterior).min() >= -1e-14


def test_scalar_known_gain_and_branch_counterexample():
    p = np.array([[1.]])
    ordinary, po, _, _ = update([np.pi-.1], p, [-np.pi+.1], p, "ordinary")
    wrapped, pw, innovation, _ = update([np.pi-.1], p, [-np.pi+.1], p, "wrapped")
    assert_allclose(ordinary, [0], atol=1e-14)
    assert_allclose(wrapped, [-np.pi], atol=1e-14)
    assert_allclose(innovation, [.2], atol=1e-14)
    assert_allclose(pw, [[.5]], atol=1e-14)
    assert_array_equal(po, pw)


def test_common_chart_variants_agree_and_manifold_correction_identity():
    mu, y = np.array([.1, -.2]), np.array([.3, -.1])
    p, r = np.eye(2)*.3, np.eye(2)*.2
    a = update(mu, p, y, r, "ordinary")
    b = update(mu, p, y, r, "wrapped")
    assert_array_equal(a[0], b[0])
    k, _, _ = gain_and_covariance(p, r)
    assert_allclose(np.exp(1j*b[0]), np.exp(1j*mu)*np.exp(1j*(k@b[2])), atol=1e-15)


def test_local_prediction_measurement_and_reset_jacobians():
    center = np.array([np.pi-.001, -np.pi+.001])
    shift, correction = np.array([.1, -.1]), np.array([.03, -.04])
    def f(error):
        truth = wrap(center+error)
        return wrap(wrap(truth+shift)-wrap(center+shift))
    def h(error):
        return wrap(wrap(center+error)-center)
    def reset(error):
        return wrap(wrap(center+error)-wrap(center+correction))
    for function in (f, h, reset):
        point = np.array([.02, -.02])
        eps = 1e-6
        jac = np.column_stack([(function(point+eps*e)-function(point-eps*e))/(2*eps) for e in np.eye(2)])
        assert_allclose(jac, np.eye(2), atol=5e-10, rtol=0)


@pytest.mark.parametrize("innovation", ["ordinary", "wrapped"])
def test_batch_matches_serial_and_no_q_before_initial_observation(innovation):
    rng = np.random.default_rng(98)
    observations = wrap(rng.normal(size=(3, 12, 2))+3)
    mu0 = np.array([3., -3.])
    rates = rng.normal(size=(11, 2))
    p0, q, r = np.eye(2)*.2, np.eye(2)*.03, np.array([[.4, .08], [.08, .2]])
    schedule = covariance_schedule(p0, q, r, 12)
    estimates, _, failures = replay_batch(observations, mu0, rates, .1, schedule, innovation)
    assert np.all(failures == -1)
    for trial in range(3):
        mu, p = mu0.copy(), p0.copy()
        for tick in range(12):
            if tick:
                mu, p = predict(mu, p, rates[tick-1], q, .1)
            mu, p, _, _ = update(mu, p, observations[trial, tick], r, innovation)
            assert_allclose(mu, estimates[trial, tick], atol=1e-12, rtol=0)
            assert_allclose(p, schedule.covariances[tick], atol=1e-14, rtol=0)
    assert_allclose(schedule.covariances[0], np.linalg.inv(np.linalg.inv(p0)+np.linalg.inv(r)), atol=1e-14)


def test_wrapped_filter_invariant_under_same_physical_origin_shift():
    rng = np.random.default_rng(31)
    y = wrap(rng.normal(size=(5, 20, 2))+3)
    center, offset = np.array([3., -3.]), np.array([1.1, -.7])
    rates = np.tile([.2, -.1], (19, 1))
    schedule = covariance_schedule(np.eye(2)*.2, np.eye(2)*.03, np.eye(2)*.1, 20)
    a = replay_batch(y, center, rates, .1, schedule, "wrapped")[0]
    b = replay_batch(wrap(y+offset), wrap(center+offset), rates, .1, schedule, "wrapped")[0]
    assert_allclose(np.exp(1j*(a+offset)), np.exp(1j*b), atol=1e-13, rtol=0)


def test_covariance_failure_is_not_regularized_and_replay_failure_retained():
    with pytest.raises(np.linalg.LinAlgError):
        gain_and_covariance(np.eye(2), np.array([[1., 2.], [2., 1.]]))
    with pytest.raises(ValueError):
        covariance_schedule(np.eye(2), -np.eye(2), np.eye(2), 2)
    schedule = covariance_schedule(np.eye(2), np.eye(2), np.eye(2), 2)
    schedule.gains[0] = np.nan
    estimates, _, failures = replay_batch(np.zeros((3, 2, 2)), [0, 0], np.zeros((1, 2)), .1, schedule, "wrapped")
    assert np.all(failures == 0)
    assert np.all(np.isnan(estimates))
