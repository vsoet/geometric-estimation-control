import numpy as np
import pytest

casadi = pytest.importorskip("casadi")

from geometric_estimation.experiments.attitude_mpc import NominalMPC, predictor
from geometric_estimation.experiments.attitude_pointing import pd_command
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth


def test_predictor_preserves_rotation_and_has_principal_axis_rate_limit():
    j = np.diag([1.8, 2.3, 3.1])
    rotation, rate = predictor(j, .05)(np.eye(3), [0., 0., 0.], [.09, 0., 0.])
    r = np.asarray(rotation)
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-15)
    np.testing.assert_allclose(np.linalg.det(r), 1., atol=1e-15)
    np.testing.assert_allclose(np.asarray(rate).ravel(), [.0025, 0., 0.], atol=1e-15)


def test_real_solver_iteration_failure_uses_feedback():
    plant = dict(inertia_kg_m2=np.diag([1.8, 2.3, 3.1]), control_period_s=.1,
                 truth_substeps_per_interval=4, control_intervals=100,
                 axis_limits_nm=[.12, .1, .08], initial_rotation_vector_rad=[.1,.2,.3])
    ref, _ = slew_hold_truth(plant, dict(angle_deg=30, duration_s=6, torque_ramp_s=.25))
    baseline = dict(kp_nm_per_rad=[1.8, 2.3, 3.1], kd_nm_s_per_rad=[3.6, 4.6, 6.2])
    config = dict(horizon_steps=4, attitude_weight=70, rate_weight=6, effort_weight=.25,
                  terminal_multiplier=5, max_iterations=40, tolerance=1e-7,
                  deadline_ms=5000, forced_failure_tick=0)
    controller = NominalMPC(plant, ref, baseline, config, inject_failure=True)
    r, w = ref.rotation_b_to_i[0], np.array([.02, .01, 0.])
    expected = pd_command(r, w, r, ref.rate_body_rad_s[0], ref.applied_body_nm[0],
                          np.asarray(baseline["kp_nm_per_rad"]), np.asarray(baseline["kd_nm_s_per_rad"]))
    np.testing.assert_allclose(controller(0, r, w), expected)
    assert "Maximum_Iterations" in controller.records[0]["fallback"]
    assert controller.last is None
    u = controller(1, ref.rotation_b_to_i[4], ref.rate_body_rad_s[4])
    assert controller.records[-1]["fallback"] is None
    assert np.all(np.abs(u) <= controller.limits)
