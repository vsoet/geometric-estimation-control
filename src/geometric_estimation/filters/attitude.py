"""Nine-state EKFs. See docs/attitude_ekf.md for coordinates and derivatives."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.linalg import block_diag
from scipy.spatial.transform import Rotation

from geometric_estimation.geometry.so3 import exp_so3, hat, log_so3


I3 = np.eye(3)
METHODS = ("coordinate", "multiplicative")
CUT_MARGIN_RAD = 1e-8


class FilterFailure(ArithmeticError):
    """The current local linearization or covariance is unusable."""


def right_jacobian(a):
    """Right-trivialized differential of Exp at a rotation vector."""
    t = np.linalg.norm(a)
    k = hat(a)
    if t < 1e-3:
        b = .5 + t*t*(-1/24 + t*t/720)
        c = 1/6 + t*t*(-1/120 + t*t/5040)
    else:
        b = 2*(math.sin(t/2)/t)**2
        c = (t - math.sin(t))/t**3
    return I3 - b*k + c*(k @ k)


def mrp_basis(p):
    """Derivative of MRP coordinates with respect to a small right rotation."""
    return ((1 - p@p)*I3 + 2*hat(p) + 2*np.outer(p, p))/4


def primary_mrp(p):
    """Choose the primary sheet after addition. Return its full attitude reset."""
    squared = p @ p
    if squared <= 1:
        return p, I3, False
    return -p/squared, -I3/squared + 2*np.outer(p, p)/squared**2, True


@dataclass(frozen=True)
class Mean:
    attitude: np.ndarray  # a native MRP vector or a body-to-inertial matrix
    rate: np.ndarray
    bias: np.ndarray

    def rotation(self):
        if self.attitude.shape == (3,):
            return Rotation.from_mrp(self.attitude).as_matrix()
        return self.attitude

    def basis(self):
        """Map right attitude increments to native coordinate increments."""
        return mrp_basis(self.attitude) if self.attitude.shape == (3,) else I3


def transition(mean, inertia, torque, h):
    """Physical midpoint step, exact discrete state Jacobian and sheet-switch flag."""
    w = mean.rate

    def acceleration(rate):
        return np.linalg.solve(inertia, torque - np.cross(rate, inertia @ rate))

    def slope(rate):
        return np.linalg.solve(inertia, hat(inertia @ rate) - hat(rate) @ inertia)

    v = w + .5*h*acceleration(w)
    dv = I3 + .5*h*slope(w)
    a = h*v
    e = exp_so3(a)
    switched = False
    if mean.attitude.shape == (3,):
        # Carry the quaternion lift across the step before selecting its sheet.
        old = Rotation.from_mrp(mean.attitude)
        q = (old * Rotation.from_rotvec(a)).as_quat()  # vector first, scalar last
        switched = bool(q[3] < 0)
        if switched:
            q = -q
        attitude = q[:3]/(1 + q[3])
    else:
        attitude = mean.attitude @ e
    after = Mean(attitude, w + h*acceleration(v), mean.bias)
    c = after.basis()
    f = np.eye(9)
    f[:3, :3] = c @ e.T @ np.linalg.solve(mean.basis(), I3)
    f[:3, 3:6] = c @ right_jacobian(a) @ (h*dv)
    f[3:6, 3:6] = I3 + h*slope(v) @ dv
    return after, f, switched


def observation(mean, gyro, orientation, gyro_cov, orientation_cov):
    """Use one frozen observation chart; both sensors may arrive together."""
    residuals, rows, noises = [], [], []
    if gyro is not None:
        rows.append(np.hstack((np.zeros((3, 3)), I3, I3)))
        residuals.append(gyro - (mean.rate + mean.bias))
        noises.append(gyro_cov)
    if orientation is not None:
        r = log_so3(mean.rotation().T @ orientation)
        if np.linalg.norm(r) >= np.pi - CUT_MARGIN_RAD:
            raise FilterFailure("orientation innovation reaches the principal-log cut")
        rows.append(np.hstack((np.linalg.solve(mean.basis(), I3), np.zeros((3, 6)))))
        residuals.append(r)
        noises.append(orientation_cov)
    return np.concatenate(residuals), np.vstack(rows), block_diag(*noises)


def inject(mean, correction):
    """Move the mean and map the centered pre-injection error to its new chart."""
    d = correction[:3]
    if mean.attitude.shape == (3,):
        attitude, g, switched = primary_mrp(mean.attitude + d)
    else:
        if np.linalg.norm(d) >= np.pi - CUT_MARGIN_RAD:
            raise FilterFailure("multiplicative correction exceeds the local rotation chart")
        attitude, g, switched = mean.attitude @ exp_so3(d), right_jacobian(d), False
    after = Mean(attitude, mean.rate + correction[3:6], mean.bias + correction[6:])
    return after, block_diag(g, I3, I3), switched


def checked_covariance(p):
    if not np.isfinite(p).all() or not np.allclose(p, p.T, atol=1e-13, rtol=1e-11):
        raise FilterFailure("nonfinite or asymmetric covariance")
    symmetric = .5*(p+p.T)
    try:
        np.linalg.cholesky(symmetric)
    except np.linalg.LinAlgError as exc:
        raise FilterFailure("covariance is not positive definite") from exc
    return symmetric


class AttitudeFilter:
    """Shared prior, additive process noise, local sensor regression and output."""

    def __init__(self, method, config):
        if method not in METHODS:
            raise ValueError("unknown attitude filter")

        def vector(name, size=3):
            a = np.asarray(config[name], dtype=float)
            if a.shape != (size,) or not np.isfinite(a).all():
                raise ValueError(f"invalid {name}")
            return a

        def diagonal_noise(name, size=3, *, positive=False):
            a = vector(name, size)
            if np.any(a < 0) or (positive and np.any(a == 0)):
                raise ValueError(f"invalid noise scale in {name}")
            return np.diag(a*a)

        self.inertia = np.asarray(config["inertia_kg_m2"], dtype=float)
        if (self.inertia.shape != (3, 3) or not np.isfinite(self.inertia).all()
                or not np.array_equal(self.inertia, self.inertia.T)
                or np.min(np.linalg.eigvalsh(self.inertia)) <= 0):
            raise ValueError("inertia must be symmetric positive definite")
        hold = config["torque_hold_s"]
        if not np.isfinite(hold) or hold <= 0:
            raise ValueError("invalid torque hold duration")
        torque_cov = diagonal_noise("torque_half_width_nm")/3
        inverse = np.linalg.solve(self.inertia, I3)
        self.rate_density = hold * inverse @ torque_cov @ inverse.T
        self.bias_increment = diagonal_noise("bias_increment_std_rad_s")
        self.gyro_cov = diagonal_noise("gyro_std_rad_s", positive=True)
        self.orientation_cov = diagonal_noise("orientation_std_rad", positive=True)
        r = exp_so3(vector("prior_rotation_vector_rad"))
        attitude = Rotation.from_matrix(r).as_mrp() if method == "coordinate" else r
        self.mean = Mean(attitude, vector("prior_rate_rad_s"), vector("prior_bias_rad_s"))
        c = block_diag(self.mean.basis(), I3, I3)
        self.p = checked_covariance(c @ diagonal_noise("prior_std", 9, positive=True) @ c.T)
        self.switches = 0

    def process_covariance(self, h, c, bias_tick):
        d = self.rate_density
        q = np.zeros((9, 9))
        q[:3, :3] = (h**3/3) * c @ d @ c.T
        q[:3, 3:6] = (h*h/2) * c @ d
        q[3:6, :3] = q[:3, 3:6].T
        q[3:6, 3:6] = h*d
        if bias_tick:
            q[6:, 6:] = self.bias_increment
        return q

    def update(self, gyro, orientation):
        if gyro is None and orientation is None:
            return
        r, h, noise = observation(self.mean, gyro, orientation, self.gyro_cov, self.orientation_cov)
        ph = self.p @ h.T
        gain = np.linalg.solve(h @ ph + noise, ph.T).T
        mean, reset, switched = inject(self.mean, gain @ r)
        a = np.eye(9) - gain @ h
        post = a @ self.p @ a.T + gain @ noise @ gain.T
        self.p = checked_covariance(reset @ post @ reset.T)
        self.mean = mean
        self.switches += switched

    def body_covariance(self):
        d = block_diag(np.linalg.solve(self.mean.basis(), I3), I3, I3)
        return d @ self.p @ d.T


class AttitudeEKF(AttitudeFilter):
    """Two native charts for the Jacobian-based midpoint prediction."""

    def predict(self, torque, h, *, bias_tick):
        if not np.isfinite(h) or h <= 0:
            raise ValueError("prediction requires a positive finite interval")
        mean, f, switched = transition(self.mean, self.inertia, torque, h)
        q = self.process_covariance(h, mean.basis(), bias_tick)
        self.p = checked_covariance(f @ self.p @ f.T + q)
        self.mean = mean
        self.switches += switched
