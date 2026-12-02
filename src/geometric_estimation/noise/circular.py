"""Copula rejection and bounded-discretization inverse CDF; docs/noise_models.md."""

from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from scipy.integrate import cumulative_trapezoid, quad
from scipy.special import i0e


def _kappa(kappa):
    k = float(kappa)
    if not np.isfinite(k) or not 0 <= k <= 32:
        raise ValueError("validated concentration domain is 0 <= kappa <= 32")
    return k


def density(x, kappa):
    """Zero-location von Mises density on the chosen cut, periodically extended."""
    k = _kappa(kappa)
    return np.exp(k * (np.cos(np.asarray(x, dtype=np.float64)) - 1)) / (2 * np.pi * i0e(k))


@dataclass(frozen=True)
class InverseCDF:
    kappa: float
    x: np.ndarray
    cdf: np.ndarray
    discretization_bound: float
    normalization: float

    def __call__(self, u):
        q = np.asarray(u, dtype=np.float64)
        if not np.all(np.isfinite(q)) or np.any((q < 0) | (q > 1)):
            raise ValueError("quantiles must be finite and in [0, 1]")
        if self.kappa == 0:
            return 2 * np.pi * q - np.pi
        # Right search skips any repeated CDF values caused by tail rounding.
        # Interior quantiles are interpolated only across a positive mass interval.
        right = np.clip(np.searchsorted(self.cdf, q, side="right"), 1, len(self.x)-1)
        left = right - 1
        width = self.cdf[right] - self.cdf[left]
        fraction = np.divide(q-self.cdf[left], width, out=np.zeros_like(q), where=width > 0)
        values = self.x[left] + fraction * (self.x[right]-self.x[left])
        # Explicit endpoints for the auxiliary closed-interval quantile function.
        return np.where(q == 0, -np.pi, np.where(q == 1, np.pi, values))

    def audit(self):
        """Independent adaptive quadrature at 81 quantiles; empirical, not certified."""
        q = np.unique(np.r_[np.linspace(0, 1, 65), np.geomspace(1e-12, 1e-2, 8),
                            1 - np.geomspace(1e-12, 1e-2, 8)])
        # Deliberately do not reuse i0e or the tabulated normalization.
        integrand = lambda t: np.exp(self.kappa * np.cos(t))
        normalizer = quad(integrand, -np.pi, np.pi, epsabs=1e-11, epsrel=1e-12)[0]
        residuals = []
        errors = []
        for u, x in zip(q, self(q)):
            value, error = quad(integrand, -np.pi, x, epsabs=1e-11, epsrel=1e-12)
            residuals.append(abs(value / normalizer - u))
            errors.append(error / normalizer)
        return {
            "kappa": self.kappa,
            "grid_points": len(self.x),
            "cdf_discretization_bound_exact_arithmetic": self.discretization_bound,
            "max_audited_cdf_residual": float(max(residuals)),
            "max_quad_reported_absolute_error_scaled": float(max(errors)),
            "audit_quantiles": len(q),
            "table_normalization": self.normalization,
            "rounded_zero_mass_intervals": int(np.count_nonzero(np.diff(self.cdf) == 0)),
        }


@lru_cache(maxsize=16)
def inverse_cdf(kappa, tolerance=1e-6):
    """Build a CDF table meeting the derived exact-arithmetic probability bound.

    The bound excludes floating point and special-function evaluation error.
    Tail angle accuracy is NOT implied by a probability-space bound.
    """
    k = _kappa(kappa)
    if not np.isfinite(tolerance) or not 1e-10 <= tolerance <= 1e-2:
        raise ValueError("tolerance must be in [1e-10, 1e-2]")
    peak = 1 / (2 * np.pi * i0e(k))
    intervals = 4096
    while True:
        h = 2 * np.pi / intervals
        e = 2 * np.pi * h**2 * (k + k*k) * peak / 12
        bound = 2 * e / (1 - e) + h*h * k * peak / 8 if e < 1 else np.inf
        if bound <= tolerance:
            break
        intervals *= 2
        if intervals > 2**22:
            raise ValueError("requested tolerance exceeds the table memory budget")
    x = np.linspace(-np.pi, np.pi, intervals + 1)
    cdf = cumulative_trapezoid(density(x, k), x, initial=0)
    normalization = float(cdf[-1])
    cdf /= normalization
    if k == 0:
        cdf = (x + np.pi) / (2 * np.pi)
        normalization = 1.0
    x.flags.writeable = False
    cdf.flags.writeable = False
    return InverseCDF(k, x, cdf, float(bound), normalization)


def sample_copula(rng, size, dependence):
    """Rejection sampler for 1 + dependence*cos(2*pi*(u-v)).

    Return all-proposal acceptance diagnostics (including unused accepted rows).
    This avoids reporting size/proposals as an acceptance estimate after batching.
    """
    lam = float(dependence)
    if not np.isfinite(lam) or abs(lam) >= 1:
        raise ValueError("dependence must satisfy |lambda| < 1")
    if isinstance(size, bool) or not isinstance(size, (int, np.integer)) or size < 0:
        raise ValueError("size must be a nonnegative integer")
    chunks = []
    retained = accepted = proposed = 0
    while retained < size:
        count = max(256, int(np.ceil((size - retained) * (1 + abs(lam)))))
        uv = rng.random((count, 2))
        keep = rng.random(count) < (1 + lam * np.cos(2*np.pi*(uv[:, 0]-uv[:, 1]))) / (1 + abs(lam))
        batch = uv[keep]
        accepted += len(batch)
        proposed += count
        chunks.append(batch[:size-retained])
        retained += len(chunks[-1])
    return (np.concatenate(chunks) if chunks else np.empty((0, 2))), {
        "proposals": proposed, "accepted_proposals": accepted, "returned_samples": int(size),
        "observed_acceptance": accepted / proposed if proposed else None,
        "theoretical_acceptance": 1 / (1 + abs(lam)),
    }


def sample_von_mises_pair(rng, size, kappas, dependence=0.0, tolerance=1e-6):
    """Independent/dependent pairs with identical marginal inversion machinery."""
    if len(kappas) != 2:
        raise ValueError("exactly two concentrations are required")
    tables = [inverse_cdf(float(k), tolerance) for k in kappas]
    uv, diagnostics = sample_copula(rng, size, dependence)
    angles = np.column_stack([table(uv[:, j]) for j, table in enumerate(tables)])
    return angles, uv, diagnostics
