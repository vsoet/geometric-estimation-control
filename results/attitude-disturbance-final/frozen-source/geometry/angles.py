"""Principal representatives in [-pi, pi); see mathematical_model.md."""

import numpy as np


def wrap(angle):
    """Wrap finite float64 angles; pi ties select -pi.

    For very large angles, input rounding already loses phase information.
    No uniform absolute-error guarantee is asserted over all float64 inputs.
    """
    a = np.asarray(angle, dtype=np.float64)
    if not np.all(np.isfinite(a)):
        raise ValueError("angles must be finite")
    # Preserve already-canonical values, including numbers next to the cut.
    r = np.remainder(a, 2 * np.pi)
    r = np.where(r >= np.pi, r - 2 * np.pi, r)
    return np.where((a >= -np.pi) & (a < np.pi), a, r)


def wrapping_example(epsilon=0.1):
    """The brief's two-angle example, not a filter-performance comparison."""
    if not np.isfinite(epsilon) or not 0 < epsilon < np.pi / 2:
        raise ValueError("epsilon must lie in (0, pi/2)")
    angles = np.array([np.pi - epsilon, -np.pi + epsilon])
    z = np.exp(1j * angles).sum()
    return {
        "epsilon_rad": float(epsilon),
        "angles_rad": angles.tolist(),
        "arithmetic_mean_rad": float(angles.mean()),
        "circular_mean_rad": float(wrap(np.angle(z))),
        "resultant_length": float(abs(z) / 2),
        "mean_disagreement_rad": float(abs(wrap(np.angle(z) - angles.mean()))),
    }
