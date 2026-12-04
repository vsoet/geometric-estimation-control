"""Independent centered-difference audits of the native nine-dimensional EKF maps."""

import numpy as np
from scipy.spatial.transform import Rotation

from geometric_estimation.filters.attitude import METHODS, Mean, inject, observation, transition


def centered(fun, step):
    return np.column_stack([(fun(step*e)-fun(-step*e))/(2*step) for e in np.eye(9)])


def audit():
    inertia = np.array([[1.9, .12, 0], [.12, 2.4, -.08], [0, -.08, 3.]])
    torque = np.array([.13, -.09, .05])
    p = np.diag(np.linspace(.001, .009, 9)) + .0001*np.ones((9, 9))
    h = .09
    rows = []
    fixtures = [
        ("zero", [0, 0, 0], [0, 0, 0], [0, 0, 0]),
        ("general", [.7, -.3, .5], [-.6, .45, .4], [.18, -.12, .08]),
        ("cross_half_turn", [np.pi-.04, 0, 0], [.95, .1, -.13], [.12, .03, -.02]),
        ("near_half_turn", [0, np.pi-.002, 0], [.12, -.6, -.2], [0, -.03, .02]),
    ]
    for method in METHODS:
        for case, rotvec, rate, attitude_correction in fixtures:
            rotated = Rotation.from_rotvec(rotvec)
            coord = method == "coordinate"
            attitude = rotated.as_mrp() if coord else rotated.as_matrix()
            initial = Mean(attitude, np.asarray(rate, dtype=float), np.array([.03, -.04, .07]))
            correction = np.r_[attitude_correction, [.01, .02, -.03, .04, -.05, .02]]
            predicted, f, pred_switch = transition(initial, inertia, torque, h)
            corrected, g, reset_switch = inject(initial, correction)
            _, obs, _ = observation(initial, initial.rate+initial.bias, rotated.as_matrix(), np.eye(3), np.eye(3))

            def physical(delta):
                r = (Rotation.from_mrp(attitude+delta[:3]) if coord else
                     rotated * Rotation.from_rotvec(delta[:3]))
                return r, initial.rate+delta[3:6], initial.bias+delta[6:]

            def error(r, w, b, base):
                dr = (r.as_mrp()-base.attitude if coord else
                      (Rotation.from_matrix(base.attitude).inv()*r).as_rotvec())
                return np.r_[dr, w-base.rate, b-base.bias]

            def step_map(delta):
                r, w, b = physical(delta)
                def acceleration(x):
                    return np.linalg.solve(inertia, torque - np.cross(x, inertia @ x))
                mid = w+h/2*acceleration(w)
                return error(r*Rotation.from_rotvec(h*mid), w+h*acceleration(mid), b, predicted)

            def sensor_map(delta):
                r, w, b = physical(delta)
                return np.r_[w+b, (rotated.inv()*r).as_rotvec()]

            def reset_map(e):
                return error(*physical(correction+e), corrected)

            for eps in (1e-5, 5e-6):
                df, dh, dg = [centered(fun, eps) for fun in (step_map, sensor_map, reset_map)]
                rows.append({"method": method, "case": case, "step": eps,
                             "prediction_switched": pred_switch, "reset_switched": reset_switch,
                             "prediction_max_abs": float(abs(df-f).max()),
                             "observation_max_abs": float(abs(dh-obs).max()),
                             "reset_max_abs": float(abs(dg-g).max()),
                             "reset_covariance_max_abs": float(abs(dg@p@dg.T - g@p@g.T).max())})
    return rows
