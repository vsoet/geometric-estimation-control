"""Same gain/correction, ordinary versus wrapped innovations; see derivations."""
from dataclasses import dataclass
import numpy as np
from geometric_estimation.geometry.angles import wrap


def _covariance(value, d, name, semidefinite=False):
    a = np.asarray(value, dtype=np.float64)
    if a.shape != (d, d) or not np.all(np.isfinite(a)) or not np.allclose(a, a.T, atol=1e-12, rtol=0):
        raise ValueError(f"{name} must be finite, symmetric, and shape ({d},{d})")
    if semidefinite:
        if np.min(np.linalg.eigvalsh(a)) < 0:
            raise ValueError(f"{name} must be positive semidefinite")
    else:
        np.linalg.cholesky(a)
    return a


def gain_and_covariance(prior, noise):
    """Validated Joseph update; no inverse, diagonal loading, or hidden reset."""
    p = np.asarray(prior, dtype=np.float64)
    if p.ndim != 2 or p.shape[0] != p.shape[1] or p.shape[0] == 0:
        raise ValueError("prior must be a nonempty square matrix")
    d = len(p)
    p = _covariance(p, d, "prior")
    r = _covariance(noise, d, "observation covariance")
    s = p+r
    np.linalg.cholesky(s)
    gain = np.linalg.solve(s.T, p.T).T
    residual = np.eye(d)-gain
    raw = residual@p@residual.T + gain@r@gain.T
    posterior = (raw+raw.T)/2
    if not np.all(np.isfinite(posterior)):
        raise FloatingPointError("nonfinite posterior covariance")
    np.linalg.cholesky(posterior)
    return gain, posterior, float(np.max(abs(posterior-raw)))


def predict(mean, covariance, rate, process_covariance, dt):
    mean, rate = np.asarray(mean, dtype=np.float64), np.asarray(rate, dtype=np.float64)
    if mean.ndim != 1 or rate.shape != mean.shape or not np.isfinite(dt) or dt <= 0:
        raise ValueError("invalid state, rate or time step")
    p = _covariance(covariance, len(mean), "prior")
    q = _covariance(process_covariance, len(mean), "process covariance", semidefinite=True)
    return wrap(mean+dt*rate), p+q


def update(mean, covariance, measurement, noise_covariance, innovation="wrapped"):
    mean, y = np.asarray(mean, dtype=np.float64), np.asarray(measurement, dtype=np.float64)
    if mean.ndim != 1 or y.shape != mean.shape or not np.all(np.isfinite(mean)) or not np.all(np.isfinite(y)):
        raise ValueError("invalid state or observation")
    if innovation not in ("ordinary", "wrapped"):
        raise ValueError("innovation must be ordinary or wrapped")
    gain, posterior, correction = gain_and_covariance(covariance, noise_covariance)
    if gain.shape != (len(mean), len(mean)):
        raise ValueError("state and covariance dimensions differ")
    residual = y-mean
    if innovation == "wrapped":
        residual = wrap(residual)
    return wrap(mean+gain@residual), posterior, residual, correction


@dataclass
class Schedule:
    gains: np.ndarray
    covariances: np.ndarray
    max_symmetrization_rad2: float


def covariance_schedule(initial_covariance, process_covariance, noise_covariance, ticks):
    if type(ticks) is not int or ticks < 1:
        raise ValueError("ticks must be a positive integer")
    p = np.array(initial_covariance, dtype=np.float64, copy=True)
    if p.ndim != 2 or p.shape[0] == 0 or p.shape[0] != p.shape[1]:
        raise ValueError("initial covariance must be square")
    q = _covariance(process_covariance, len(p), "process covariance", semidefinite=True)
    gains, covariances, max_sym = [], [], 0.
    for k in range(ticks):
        if k:
            p = p+q
        gain, p, sym = gain_and_covariance(p, noise_covariance)
        gains.append(gain)
        covariances.append(p)
        max_sym = max(max_sym, sym)
    return Schedule(np.array(gains), np.array(covariances), max_sym)


def replay_batch(measurements, initial_mean, rates, dt, schedule, innovation):
    """Batched trials with a common deterministic covariance schedule.

    Returns estimates, seam counts, and first numerical failure ticks (-1=none).
    This throughput implementation is not used to claim serial latency.
    """
    y = np.asarray(measurements, dtype=np.float64)
    rates, initial_mean = np.asarray(rates, dtype=np.float64), np.asarray(initial_mean, dtype=np.float64)
    if y.ndim != 3:
        raise ValueError("measurements must have shape (trials,ticks,dimension)")
    n, ticks, d = y.shape
    if n < 1 or ticks < 1 or initial_mean.shape != (d,) or rates.shape != (ticks-1, d):
        raise ValueError("incompatible replay shapes")
    if schedule.gains.shape != (ticks, d, d) or innovation not in ("ordinary", "wrapped"):
        raise ValueError("invalid schedule or innovation")
    if not np.isfinite(dt) or dt <= 0 or not all(np.all(np.isfinite(a)) for a in (y, rates, initial_mean)):
        raise ValueError("finite inputs and positive dt required")
    estimates = np.full_like(y, np.nan)
    means = np.tile(wrap(initial_mean), (n, 1))
    failure_tick = np.full(n, -1, dtype=np.int64)
    seam_count = np.zeros(n, dtype=np.int64)
    for k in range(ticks):
        active = np.flatnonzero(failure_tick < 0)
        if not len(active):
            break
        if k:
            means[active] = wrap(means[active]+dt*rates[k-1])
        residual = y[active, k]-means[active]
        seam_count[active] += np.any(abs(residual) > np.pi, axis=1)
        if innovation == "wrapped":
            residual = wrap(residual)
        with np.errstate(over="ignore", invalid="ignore"):
            candidate = means[active]+residual@schedule.gains[k].T
        valid = np.all(np.isfinite(candidate), axis=1)
        failure_tick[active[~valid]] = k
        means[active[valid]] = wrap(candidate[valid])
        estimates[active[valid], k] = means[active[valid]]
    return estimates, seam_count, failure_tick
