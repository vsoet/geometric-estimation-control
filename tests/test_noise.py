import numpy as np
import pytest
from numpy.testing import assert_allclose, assert_array_equal
from scipy.integrate import quad

from geometric_estimation.noise.circular import density, inverse_cdf, sample_copula, sample_von_mises_pair


@pytest.mark.parametrize("k", [0., .01, 1., 4., 8., 16., 32.])
def test_normalization_and_independent_quantile_audit(k):
    integral = quad(lambda x: density(x, k), -np.pi, np.pi, epsabs=1e-12, epsrel=1e-12)[0]
    assert_allclose(integral, 1, atol=2e-13, rtol=0)
    table = inverse_cdf(k)
    assert table.discretization_bound <= 1e-6
    audit = table.audit()
    assert audit["max_audited_cdf_residual"] <= table.discretization_bound + 2e-12
    assert abs(table.normalization-1) < 2e-11
    assert_array_equal(table([0, 1]), [-np.pi, np.pi])
    assert np.all(np.diff(table.cdf) >= 0)


def test_uniform_limit_and_refinement():
    u = np.linspace(0, 1, 1001)
    assert_allclose(inverse_cdf(0)(u), 2*np.pi*u-np.pi, atol=1e-14)
    coarse, fine = inverse_cdf(8., 1e-4), inverse_cdf(8., 1e-7)
    assert fine.audit()["max_audited_cdf_residual"] < coarse.audit()["max_audited_cdf_residual"]
    assert fine.discretization_bound < coarse.discretization_bound


def test_quantile_tail_rounding_and_support():
    q = np.unique(np.r_[0, np.nextafter(0., 1.), np.geomspace(1e-16, .1, 40),
                        .5, 1-np.geomspace(1e-16, .1, 40), np.nextafter(1., 0.), 1])
    for k in (0., 4., 32.):
        x = inverse_cdf(k)(q)
        assert np.all(np.isfinite(x))
        assert np.all(np.diff(x) >= 0)
        assert np.all((x[:-1] >= -np.pi) & (x[:-1] < np.pi))


@pytest.mark.parametrize("lam", [-.8, 0., .8])
def test_sampler_matches_marginals_and_fourier_moments(lam):
    n = 60000
    angles, uv, stats = sample_von_mises_pair(np.random.default_rng(775), n, [0., 4.], lam)
    assert angles.dtype == np.float64
    assert np.all((-np.pi <= angles) & (angles < np.pi))
    # Explicit union-Hoeffding tolerances, derived in docs/noise_models.md.
    moment_tol = np.sqrt(2*np.log(2*32/1e-6)/n)
    cdf_tol = np.sqrt(np.log(2*32/1e-6)/(2*n))
    for j, k in enumerate([0., 4.]):
        expected = quad(lambda x: np.cos(x)*density(x, k), -np.pi, np.pi)[0]
        b = inverse_cdf(k).discretization_bound
        assert abs(np.cos(angles[:, j]).mean()-expected) < moment_tol+4*b
        assert abs(np.sin(angles[:, j]).mean()) < moment_tol+4*b
        for x in [-2, -1, 0, 1, 2]:
            cdf = quad(lambda t: density(t, k), -np.pi, x)[0]
            assert abs(np.mean(angles[:, j] <= x)-cdf) < cdf_tol+b
        assert abs(uv[:, j].mean()-.5) < cdf_tol
    delta = 2*np.pi*(uv[:, 0]-uv[:, 1])
    assert abs(np.cos(delta).mean()-lam/2) < moment_tol
    assert abs(np.sin(delta).mean()) < moment_tol
    assert abs(np.mean(np.cos(delta)**2)-.5) < cdf_tol
    assert abs(stats["observed_acceptance"]-stats["theoretical_acceptance"]) < .01


def test_copula_normalization_marginals_and_replay():
    grid = (np.arange(1024)+.5)/1024
    for lam in [-.99, 0, .99]:
        c = 1+lam*np.cos(2*np.pi*(grid[:, None]-grid[None, :]))
        assert np.min(c) > 0
        assert_allclose(c.mean(axis=0), 1, atol=2e-15, rtol=0)
        assert_allclose(c.mean(axis=1), 1, atol=2e-15, rtol=0)
    a = sample_von_mises_pair(np.random.default_rng(10), 200, [4, 8], .8)
    b = sample_von_mises_pair(np.random.default_rng(10), 200, [4, 8], .8)
    assert_array_equal(a[0], b[0])
    assert_array_equal(a[1], b[1])
    assert a[2] == b[2]
    empty, stats = sample_copula(np.random.default_rng(1), 0, 0)
    assert empty.shape == (0, 2)
    assert stats["observed_acceptance"] is None


@pytest.mark.parametrize("k", [-1, 33, np.inf, np.nan])
def test_invalid_concentration(k):
    with pytest.raises(ValueError):
        inverse_cdf(k)


@pytest.mark.parametrize("lam", [-1, 1, np.inf, np.nan])
def test_invalid_dependence(lam):
    with pytest.raises(ValueError):
        sample_copula(np.random.default_rng(1), 5, lam)


@pytest.mark.parametrize("u", [-.1, 1.1, np.nan, np.inf])
def test_invalid_quantiles(u):
    with pytest.raises(ValueError):
        inverse_cdf(1)(u)
