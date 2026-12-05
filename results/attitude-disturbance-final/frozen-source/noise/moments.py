"""Ideal representative covariances, derived in docs/filtering_derivations.md."""
from functools import lru_cache
import numpy as np
from numpy.polynomial.legendre import leggauss
from scipy.integrate import quad
from .circular import density, inverse_cdf


@lru_cache(maxsize=64)
def marginal_terms(kappa, order=256):
    inverse_cdf(float(kappa))
    if not isinstance(order, int) or order < 8:
        raise ValueError("quadrature order must be an integer >= 8")
    nodes, weights = leggauss(order)
    x, weights = np.pi*nodes, np.pi*weights
    f = density(x, kappa)
    cdf = np.array([quad(lambda t: density(t, kappa), -np.pi, float(t),
                         epsabs=2e-13, epsrel=2e-13)[0] for t in x])
    return {
        "variance": float(weights @ (x*x*f)),
        "sine_factor": float(weights @ (x*np.sin(2*np.pi*cdf)*f)),
        "cosine_factor_symmetry_residual": float(weights @ (x*np.cos(2*np.pi*cdf)*f)),
        "mean_symmetry_residual": float(weights @ (x*f)),
        "normalization": float(weights @ f),
    }


def pair_covariance(kappas, dependence, agreement_tolerance=1e-9):
    if len(kappas) != 2 or not np.isfinite(dependence) or abs(dependence) >= 1:
        raise ValueError("two concentrations and |dependence| < 1 are required")
    matrices, audits = [], []
    for order in (128, 256):
        terms = [marginal_terms(float(k), order) for k in kappas]
        off_diagonal = dependence*terms[0]["sine_factor"]*terms[1]["sine_factor"]
        covariance = np.array([[terms[0]["variance"], off_diagonal],
                               [off_diagonal, terms[1]["variance"]]])
        np.linalg.cholesky(covariance)
        matrices.append(covariance)
        audits.append({"order": order, "marginal_terms": terms, "covariance_rad2": covariance.tolist()})
    difference = float(np.max(abs(matrices[1]-matrices[0])))
    if difference > agreement_tolerance:
        raise ArithmeticError(f"covariance quadrature did not converge: {difference}")
    return matrices[1], {"kappas": list(kappas), "lambda": float(dependence),
                         "refinement_max_absolute_difference_rad2": difference,
                         "agreement_tolerance_rad2": agreement_tolerance,
                         "quadrature": audits, "certified_roundoff_bound": False}
