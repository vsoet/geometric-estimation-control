import json
from pathlib import Path

import numpy as np
import pytest
from numpy.testing import assert_allclose
from scipy.linalg import block_diag
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.attitude_ukf import interval, recovery
from geometric_estimation.filters.attitude import AttitudeEKF, FilterFailure, Mean
from geometric_estimation.filters.attitude_ukf import AttitudeUKF, WEIGHTS, rotation_mean, sigma_offsets


CONFIG = json.loads((Path(__file__).resolve().parents[1] / "configs/attitude_ekf.json").read_text())


def dense_covariance():
    a = np.random.default_rng(4451).normal(size=(9, 9))
    return (a @ a.T + np.eye(9)) * .001


def test_weights_reconstruct_correlated_nine_state_covariance():
    p = dense_covariance()
    x = sigma_offsets(p)
    assert len(x) == 19 and np.all(WEIGHTS > 0)
    assert_allclose(WEIGHTS.sum(), 1., atol=3e-16)
    assert_allclose(WEIGHTS @ x, 0, atol=2e-17)
    assert_allclose(x.T @ (WEIGHTS[:, None] * x), p, atol=1e-17)


def scalar_propagation(f, offsets, h, u):
    points = []
    for x in offsets:
        r = Rotation.from_matrix(f.mean.rotation()) * Rotation.from_rotvec(x[:3])
        w = f.mean.rate + x[3:6]
        def accel(v):
            return np.linalg.solve(f.inertia, u - np.cross(v, f.inertia @ v))
        mid = w + h * accel(w) / 2
        points.append((r * Rotation.from_rotvec(h * mid), w + h * accel(mid), f.mean.bias + x[6:]))
    return points


def test_prediction_centers_propagated_points_and_reconstructs_dense_covariance():
    f = AttitudeUKF(CONFIG)
    f.mean = Mean(f.mean.rotation(), np.array([.37, -.25, .18]), np.array([.015, -.021, .012]))
    f.p = dense_covariance()
    torque, h = np.array([.03, -.05, .07]), .13
    points = scalar_propagation(f, sigma_offsets(f.p), h, torque)
    f.predict(torque, h, bias_tick=True)
    center = Rotation.from_matrix(f.mean.rotation())
    errors = np.vstack([np.r_[(center.inv() * r).as_rotvec(), w - f.mean.rate, b - f.mean.bias]
                        for r, w, b in points])
    assert_allclose(WEIGHTS @ errors, 0, atol=1.1e-12)
    assert np.linalg.norm(f.mean.rate - points[0][1]) > 1e-6
    d = f.rate_density
    q = np.zeros((9, 9))
    q[:6, :6] = np.block([[h**3/3*d, h**2/2*d], [h**2/2*d, h*d]])
    q[6:, 6:] = f.bias_increment
    assert_allclose(f.p, sum(a * np.outer(e, e) for a, e in zip(WEIGHTS, errors)) + q, atol=2e-15)
    np.linalg.cholesky(f.p)


def test_exact_spin_limit_and_linearized_prediction_agreement():
    cfg = dict(CONFIG, prior_rate_rad_s=[.3, 0, 0], prior_std=[1e-5] * 9,
               torque_half_width_nm=[0]*3, bias_increment_std_rad_s=[0]*3)
    f, ekf = AttitudeUKF(cfg), AttitudeEKF("multiplicative", cfg)
    r = Rotation.from_matrix(f.mean.rotation()) * Rotation.from_rotvec([.03, 0, 0])
    for filt in (ekf, f):
        filt.predict(np.zeros(3), .1, bias_tick=False)
        assert_allclose(filt.mean.rotation(), r.as_matrix(), atol=3e-13, rtol=0)
        assert_allclose(filt.mean.rate, [.3, 0, 0], atol=1e-13, rtol=0)
    assert_allclose(f.p, ekf.p, rtol=0, atol=2e-18)


@pytest.mark.parametrize("mode", ["gyro", "orientation", "joint"])
def test_update_matches_explicit_noiseless_sigma_regression_and_numerical_reset(mode):
    f = AttitudeUKF(CONFIG)
    f.p = dense_covariance()
    offsets = sigma_offsets(f.p)
    r = Rotation.from_matrix(f.mean.rotation())
    gyro, z = np.array([.031, -.025, .009]), r * Rotation.from_rotvec([.31, -.15, .07])
    def observe(rot, w, b):
        parts = []
        if mode != "orientation":
            parts.append(w + b)
        if mode != "gyro":
            parts.append((r.inv() * rot).as_rotvec())
        return np.concatenate(parts)
    y = np.array([observe(r * Rotation.from_rotvec(x[:3]), f.mean.rate + x[3:6], f.mean.bias + x[6:])
                  for x in offsets])
    ybar = WEIGHTS @ y
    y -= ybar
    cov = block_diag(*([f.gyro_cov] if mode != "orientation" else []),
                     *([f.orientation_cov] if mode != "gyro" else []))
    s = y.T @ (WEIGHTS[:, None] * y) + cov
    k = np.linalg.solve(s, y.T @ (WEIGHTS[:, None] * offsets)).T
    d = k @ (observe(z, gyro, np.zeros(3)) - ybar)
    p = f.p - k @ s @ k.T
    e = Rotation.from_rotvec(d[:3])
    def reset(v):
        return (e.inv() * Rotation.from_rotvec(d[:3] + v)).as_rotvec()
    step = 2e-6
    g = block_diag(np.column_stack([(reset(step*v) - reset(-step*v))/(2*step) for v in np.eye(3)]), np.eye(6))
    f.update(gyro if mode != "orientation" else None, z.as_matrix() if mode != "gyro" else None)
    assert_allclose(f.mean.rotation(), (r * e).as_matrix(), atol=2e-15)
    assert_allclose(np.r_[f.mean.rate, f.mean.bias], d[3:], atol=3e-15)
    assert_allclose(f.p, g @ p @ g.T, rtol=0, atol=2e-12)


def test_prediction_and_observation_commute_with_inertial_frame_change():
    a, b = AttitudeUKF(CONFIG), AttitudeUKF(CONFIG)
    s = Rotation.from_rotvec([1., -.3, .8]).as_matrix()
    b.mean = Mean(s @ a.mean.rotation(), a.mean.rate, a.mean.bias)
    a.p, b.p = dense_covariance(), dense_covariance()
    z = a.mean.rotation() @ Rotation.from_rotvec([.2, .3, -.1]).as_matrix()
    for f, measurement in ((a, z), (b, s @ z)):
        f.predict(np.array([.1, .2, -.3]), .1, bias_tick=False)
        f.update(np.ones(3)*.01, measurement)
    assert_allclose(b.mean.rotation(), s @ a.mean.rotation(), atol=2e-14)
    assert_allclose(b.mean.rate, a.mean.rate, atol=2e-14)
    assert_allclose(b.p, a.p, atol=2e-15)


def test_cut_and_nonconverged_mean_raise_diagnostic_failures():
    f = AttitudeUKF(CONFIG)
    f.p = np.eye(9)
    with pytest.raises(FilterFailure, match="sigma cloud"):
        f.update(None, f.mean.rotation())
    with pytest.raises(FilterFailure, match="sigma cloud"):
        f.predict(np.zeros(3), .01, bias_tick=True)
    rotations = np.tile(np.eye(3), (19, 1, 1))
    rotations[1] = Rotation.from_rotvec([np.pi, 0, 0]).as_matrix()
    with pytest.raises(FilterFailure, match="principal-log cut"):
        rotation_mean(rotations)
    rotations[1] = Rotation.from_rotvec([.1, 0, 0]).as_matrix()
    with pytest.raises(FilterFailure, match="converge"):
        rotation_mean(rotations, max_iterations=1)


def test_recovery_counts_elapsed_dwell_at_inclusive_band_and_resets_on_excursion():
    ticks = np.arange(0, 22, 2)
    errors = np.array([0, 0, 0, .5, .6, .5, .3, .5, .5, .5, .6])
    assert recovery(ticks, errors, 6, 10, .5, .6) == .4
    assert recovery(ticks, errors, 14, 10, .5, .6) is None
    assert interval([1., 1., 1.]) == {"n": 3, "mean": 1., "ci95": [1., 1.]}
