import json
from pathlib import Path

import numpy as np
import pytest
from numpy.testing import assert_allclose, assert_array_equal
from scipy.linalg import block_diag
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.attitude_ekf import replay
from geometric_estimation.experiments.attitude_ekf_checks import audit, centered
from geometric_estimation.filters.attitude import (
    AttitudeEKF, METHODS, FilterFailure, checked_covariance, right_jacobian)
from geometric_estimation.models.attitude_sensors import SensorReplay


ROOT = Path(__file__).resolve().parents[1]
CONFIG = json.loads((ROOT/"configs/attitude_ekf.json").read_text())


def test_full_discrete_state_observation_and_reset_differentials():
    rows = audit()
    assert len(rows) == 16
    for row in rows:
        for name in ("prediction_max_abs", "observation_max_abs", "reset_max_abs"):
            assert row[name] < 3e-8, (row, name)
        assert row["reset_covariance_max_abs"] < 2e-10
    assert all(r["reset_switched"] and r["prediction_switched"] for r in rows
               if r["method"] == "coordinate" and r["case"] == "cross_half_turn")


@pytest.mark.parametrize("angle", [0., 1e-12, .00099, .00101, 1., np.pi-1e-7])
def test_right_jacobian_independent_rotation_differences(angle):
    a = np.array([.6, -.8, 0])*angle
    origin = Rotation.from_rotvec(a)
    eps = 1e-6
    def local(d):
        return (origin.inv()*Rotation.from_rotvec(a+d)).as_rotvec()
    fd = np.column_stack([(local(eps*v)-local(-eps*v))/(2*eps) for v in np.eye(3)])
    assert_allclose(fd, right_jacobian(a), atol=4e-10, rtol=0)


@pytest.mark.parametrize("method", METHODS)
def test_actual_stacked_update_covariance_with_cross_blocks(method):
    cfg = dict(CONFIG, prior_rotation_vector_rad=[np.pi-.08, 0, 0])
    filt = AttitudeEKF(method, cfg)
    rng = np.random.default_rng(321)
    factor = rng.normal(size=(9, 9))
    filt.p = .001*factor@factor.T+.002*np.eye(9)
    old = filt.mean
    old_r = Rotation.from_matrix(old.rotation())
    z = old_r*Rotation.from_rotvec([.45, .07, -.12])
    y = np.array([.07, -.03, .015])
    def rot(d):
        return (Rotation.from_mrp(old.attitude+d) if method == "coordinate"
                else old_r*Rotation.from_rotvec(d))
    def observed(x):
        return np.r_[old.rate+x[3:6]+old.bias+x[6:], (old_r.inv()*rot(x[:3])).as_rotvec()]
    h = centered(observed, 8e-6)
    v = block_diag(filt.gyro_cov, filt.orientation_cov)
    k = np.linalg.solve(h@filt.p@h.T+v, h@filt.p).T
    d = k@np.r_[y-old.rate-old.bias, (old_r.inv()*z).as_rotvec()]
    before = (np.eye(9)-k@h)@filt.p@(np.eye(9)-k@h).T + k@v@k.T
    final_r = rot(d[:3])
    def new_error(e):
        perturbed = rot(d[:3]+e[:3])
        attitude = (perturbed.as_mrp()-final_r.as_mrp() if method == "coordinate"
                    else (final_r.inv()*perturbed).as_rotvec())
        return np.r_[attitude, e[3:]]
    g = centered(new_error, 8e-6)
    filt.update(y, z.as_matrix())
    assert_allclose(filt.mean.rotation(), final_r.as_matrix(), rtol=0, atol=3e-10)
    assert_allclose(filt.p, g@before@g.T, rtol=0, atol=1e-11)
    assert filt.switches == (1 if method == "coordinate" else 0)
    assert np.max(abs(filt.p[:3, 3:]-before[:3, 3:])) > 1e-8
    assert_allclose(filt.p, filt.p.T, rtol=0, atol=1e-15)
    np.linalg.cholesky(filt.p)


def test_common_physical_prior_and_small_error_limit():
    c, m = [AttitudeEKF(method, CONFIG) for method in METHODS]
    assert_allclose(c.mean.rotation(), m.mean.rotation(), atol=3e-16, rtol=0)
    assert_allclose(c.body_covariance(), m.body_covariance(), atol=2e-17, rtol=0)
    def difference(scale):
        left, right = [AttitudeEKF(method, CONFIG) for method in METHODS]
        z = left.mean.rotation() @ Rotation.from_rotvec(scale*np.array([.3, -.2, .15])).as_matrix()
        for filt in (left, right):
            filt.update(None, z)
        return Rotation.from_matrix(left.mean.rotation().T@right.mean.rotation()).magnitude()
    large, small = difference(.02), difference(.01)
    assert large > 1e-9 and 3.7 < large/small < 4.3


@pytest.mark.parametrize("method", METHODS)
def test_exact_constant_spin_and_covariance_at_asynchronous_ticks(method):
    # Known principal-axis spin. Orientation arrives between most gyro ticks.
    initial = Rotation.from_rotvec([.2, -.3, .15])
    rate = np.array([.4, 0, 0])
    b = np.array([.02, -.01, .03])
    cfg = dict(CONFIG, prior_rotation_vector_rad=initial.as_rotvec(), prior_rate_rad_s=rate,
               prior_bias_rad_s=b)
    gt = np.arange(0, 201, 4)
    ot = np.array([0, 41, 81, 121, 161, 200])
    def rotations(t):
        return (initial*Rotation.from_rotvec(t[:, None]/400*rate)).as_matrix()
    log = SensorReplay(400, 200, gt, np.tile(rate+b, (len(gt), 1)), ot, rotations(ot),
                       np.arange(0, 200, 20), np.zeros((10, 3)))
    path, info = replay(log, cfg, method)
    assert info["failure"] is None
    assert_array_equal(path["tick"], np.union1d(gt, ot))
    assert_allclose(path["rotation"], rotations(path["tick"]), rtol=0, atol=3e-14)
    assert_allclose(path["rate"]-rate, 0, atol=4e-15)
    assert_allclose(path["bias"]-b, 0, atol=4e-15)
    np.linalg.cholesky(path["body_covariance"])
    assert_allclose(path["body_covariance"], path["body_covariance"].transpose(0, 2, 1), atol=1e-17)


@pytest.mark.parametrize("method", METHODS)
def test_principal_cut_failure_reports_tick_time_and_prefix(method):
    prior = Rotation.from_rotvec(CONFIG["prior_rotation_vector_rad"])
    z = prior*Rotation.from_rotvec([0., np.pi, 0.])
    log = SensorReplay(400, 4, np.array([0, 4]), np.zeros((2, 3)), np.array([4]),
                       z.as_matrix()[None], np.array([0]), np.zeros((1, 3)))
    path, info = replay(log, CONFIG, method)
    assert_array_equal(path["tick"], [0])
    assert info["failure"]["tick"] == 4 and info["failure"]["time_s"] == .01
    assert "principal-log cut" in info["failure"]["reason"]
    assert info["failure"]["stage"] == "measurement update"


def test_bias_increment_clock_and_invalid_covariance():
    f = AttitudeEKF("multiplicative", CONFIG)
    p0 = f.p[6:, 6:].copy()
    f.predict(np.zeros(3), .005, bias_tick=False)
    assert_array_equal(p0, f.p[6:, 6:])
    f.predict(np.zeros(3), .005, bias_tick=True)
    assert_array_equal(p0+f.bias_increment, f.p[6:, 6:])
    with pytest.raises(FilterFailure, match="positive definite"):
        checked_covariance(np.diag([1, -1, 1]))
    with pytest.raises(FilterFailure, match="asymmetric"):
        checked_covariance(np.array([[1, .3], [0, 1]]))


def test_nondiagonal_inertia_transports_the_same_physical_process_covariance():
    cfg = dict(CONFIG, inertia_kg_m2=[[2., .3, -.2], [.3, 2.6, .2], [-.2, .2, 2.9]])
    c, m = [AttitudeEKF(method, cfg) for method in METHODS]
    t = block_diag(c.mean.basis(), np.eye(6))
    rng = np.random.default_rng(537)
    x = rng.normal(size=(9, 9))*.012
    physical = x@x.T + .001*np.eye(9)
    c.p, m.p = t@physical@t.T, physical.copy()
    for filt in (c, m):
        filt.predict(np.array([.12, -.08, .09]), .04, bias_tick=True)
    assert_allclose(c.body_covariance(), m.body_covariance(), atol=2e-17, rtol=0)
    assert_allclose(c.mean.rotation(), m.mean.rotation(), atol=5e-16, rtol=0)


@pytest.mark.parametrize("method", METHODS)
def test_previous_applied_command_and_off_grid_updates(method):
    cfg = dict(CONFIG, prior_rotation_vector_rad=[0, 0, 0])
    log = SensorReplay(100, 10, np.array([0]), np.zeros((1, 3)), np.array([], dtype=int),
                       np.empty((0, 3, 3)), np.array([0, 5]), np.array([[.12, 0, 0], [-.12, 0, 0]]))
    arrays, info = replay(log, cfg, method)
    assert info["failure"] is None
    assert_array_equal(arrays["tick"], [0, 5, 10])
    assert_allclose(arrays["rate"][:, 0], [0, .05*.12/1.8, 0], atol=2e-17)
    total_angle = .12/1.8*.05**2
    assert_allclose(Rotation.from_matrix(arrays["rotation"][-1]).as_rotvec(), [total_angle, 0, 0], atol=2e-16)
