"""Right-retracted unscented filter. See docs/attitude_ukf.md for its closure."""

import numpy as np
from scipy.spatial.transform import Rotation

from geometric_estimation.filters.attitude import (
    AttitudeFilter, CUT_MARGIN_RAD, FilterFailure, I3, Mean, checked_covariance,
)


DIM = 9
WEIGHTS = np.full(2 * DIM + 1, 1 / 20)
WEIGHTS[0] = 1 / 10
WEIGHTS.flags.writeable = False
MEAN_TOL = 1e-12


def check_chart(vectors):
    if np.any(np.linalg.norm(vectors, axis=-1) >= np.pi - CUT_MARGIN_RAD):
        raise FilterFailure("sigma cloud reaches the principal-log cut")


def sigma_offsets(p):
    directions = np.sqrt(10.) * np.linalg.cholesky(p).T
    check_chart(directions[:, :3])
    return np.vstack((np.zeros(DIM), directions, -directions))


def rotation_mean(rotations, *, max_iterations=16):
    """Solve the weighted right-log centering equation from the central point."""
    center = rotations[0]
    for _ in range(max_iterations):
        residuals = Rotation.from_matrix(center.T @ rotations).as_rotvec()
        check_chart(residuals)
        step = WEIGHTS @ residuals
        if np.linalg.norm(step) <= MEAN_TOL:
            return center, residuals
        center = center @ Rotation.from_rotvec(step).as_matrix()
    raise FilterFailure("sigma rotation mean failed to converge")


class AttitudeUKF(AttitudeFilter):
    """Unscented midpoint prediction and frozen-chart sensor update."""

    def __init__(self, config):
        super().__init__("multiplicative", config)
        self.inverse_inertia = np.linalg.solve(self.inertia, I3)

    def predict(self, torque, h, *, bias_tick):
        if not np.isfinite(h) or h <= 0:
            raise ValueError("prediction requires a positive finite interval")
        offsets = sigma_offsets(self.p)
        rotations = self.mean.attitude @ Rotation.from_rotvec(offsets[:, :3]).as_matrix()
        rates = self.mean.rate + offsets[:, 3:6]

        def acceleration(w):
            return (torque - np.cross(w, w @ self.inertia.T)) @ self.inverse_inertia.T

        mid = rates + (.5 * h) * acceleration(rates)
        rates = rates + h * acceleration(mid)
        rotations = rotations @ Rotation.from_rotvec(h * mid).as_matrix()
        center, rotation_errors = rotation_mean(rotations)
        rate = WEIGHTS @ rates
        # The constant-bias propagation preserves its weighted mean exactly.
        errors = np.column_stack((rotation_errors, rates - rate, offsets[:, 6:]))
        q = self.process_covariance(h, I3, bias_tick)
        p = checked_covariance(errors.T @ (WEIGHTS[:, None] * errors) + q)
        self.mean = Mean(center, rate, self.mean.bias)
        self.p = p

    def update(self, gyro, orientation):
        if orientation is not None:
            # The closed-form sigma observation identity needs a single log chart.
            sigma_offsets(self.p)
        super().update(gyro, orientation)

    def body_covariance(self):
        return self.p
