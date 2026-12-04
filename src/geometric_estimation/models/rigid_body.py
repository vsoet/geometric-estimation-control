"""Sampled body torques and float64 rigid-body truth in body-to-inertial coordinates."""

from dataclasses import dataclass

import numpy as np

from geometric_estimation.geometry.so3 import exp_so3, log_so3


@dataclass
class TruthTrajectory:
    time_s: np.ndarray
    rotation_b_to_i: np.ndarray
    rate_body_rad_s: np.ndarray
    input_time_s: np.ndarray
    command_body_nm: np.ndarray
    applied_body_nm: np.ndarray
    disturbance_body_nm: np.ndarray


def _array(value, name, shape=None):
    if np.iscomplexobj(value):
        raise ValueError(f"{name} must be real")
    a = np.asarray(value, dtype=np.float64)
    if not np.isfinite(a).all() or (shape is not None and a.shape != shape):
        raise ValueError(f"invalid shape or nonfinite value in {name}")
    return a


def simulate_rigid_body(inertia, initial_rotation, initial_rate, commands, disturbances,
                        axis_limits, control_period_s, substeps):
    """Integrate states at all substeps, holding each row of inputs for one interval.

    The actuator clips only commands. Disturbances are hidden, external body
    torques, added after clipping. The terminal state has no new input.
    """
    j = _array(inertia, "inertia", (3, 3))
    if not np.array_equal(j, j.T):
        raise ValueError("inertia must be symmetric")
    try:
        np.linalg.cholesky(j)
    except np.linalg.LinAlgError as exc:
        raise ValueError("inertia must be positive definite") from exc
    log_so3(initial_rotation)  # Validate group membership without projecting.
    w0 = _array(initial_rate, "initial rate", (3,))
    command = _array(commands, "commands")
    if command.ndim != 2 or command.shape[1] != 3 or len(command) == 0:
        raise ValueError("commands must have shape (positive interval count, 3)")
    disturbance = _array(disturbances, "disturbances", command.shape)
    limits = _array(axis_limits, "axis limits", (3,))
    period = float(_array(control_period_s, "control period", ()))
    if np.any(limits < 0) or period <= 0:
        raise ValueError("axis limits must be nonnegative and the control period positive")
    if isinstance(substeps, bool) or not isinstance(substeps, (int, np.integer)) or substeps < 1:
        raise ValueError("substeps must be a positive integer")

    h = period / substeps
    n_steps = len(command) * substeps
    rotations = np.empty((n_steps + 1, 3, 3))
    rates = np.empty((n_steps + 1, 3))
    rotations[0], rates[0] = initial_rotation, w0
    applied = np.clip(command, -limits, limits)
    step = 0

    def acceleration(w, torque):
        return np.linalg.solve(j, torque - np.cross(w, j @ w))

    for torque in applied + disturbance:
        for _ in range(substeps):
            w = rates[step]
            mid = w + (h / 2) * acceleration(w, torque)
            rates[step + 1] = w + h * acceleration(mid, torque)
            rotations[step + 1] = rotations[step] @ exp_so3(h * mid)
            step += 1
    if not np.isfinite(rates).all() or not np.isfinite(rotations).all():
        raise FloatingPointError("nonfinite rigid-body trajectory")
    # Form timestamps from fractions of the input period. Every input boundary
    # then uses the same float64 multiplication as its saved input timestamp.
    time_s = (np.arange(n_steps + 1) / substeps) * period
    return TruthTrajectory(time_s, rotations, rates,
                           np.arange(len(command)) * period, command.copy(), applied,
                           disturbance.copy())
