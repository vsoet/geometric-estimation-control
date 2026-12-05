"""Replayable dynamics; random sampling is kept outside the recurrence."""

import numpy as np

from geometric_estimation.geometry.angles import wrap


def simulate(theta0, rates, process_noise, measurement_noise, dt):
    """Return N+1 states/observations from N rates and process increments.

    theta0: (d,), rates/process_noise: (N,d), measurement_noise: (N+1,d).
    w[k] is a per-step angular increment, not a diffusion intensity.
    Observation y[k] measures theta[k], including the initial and final states.
    """
    initial, v, w, e = [np.asarray(a, dtype=np.float64)
                         for a in (theta0, rates, process_noise, measurement_noise)]
    if initial.ndim != 1 or initial.size == 0 or v.ndim != 2:
        raise ValueError("expected initial (d,) and rates (N,d)")
    n, d = v.shape
    if initial.shape != (d,) or w.shape != (n, d) or e.shape != (n+1, d):
        raise ValueError("incompatible state, input, or noise shapes")
    if not np.isfinite(dt) or dt <= 0 or not all(np.all(np.isfinite(a)) for a in (initial, v, w, e)):
        raise ValueError("finite arrays and positive finite dt are required")
    theta = np.empty((n+1, d), dtype=np.float64)
    theta[0] = wrap(initial)
    for k in range(n):
        theta[k+1] = wrap(theta[k] + dt*v[k] + w[k])
    return theta, wrap(theta + e)
