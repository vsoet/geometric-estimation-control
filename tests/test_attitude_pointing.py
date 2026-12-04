import numpy as np
from numpy.testing import assert_allclose

from geometric_estimation.experiments.attitude_pointing import pd_command, run_case
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.geometry.so3 import exp_so3


def test_pd_matches_exact_feedforward_and_transports_reference_vectors():
    r = exp_so3([0.2, -0.3, 0.4])
    desired = r @ exp_so3([0.06, 0., 0.])
    feedforward = np.array([0.01, 0.02, -0.03])
    omega = np.array([0.03, -0.01, 0.04])
    gain = np.array([2., 3., 4.])
    assert_allclose(pd_command(r, omega, r, omega, feedforward, gain, gain),
                    feedforward, atol=2e-15)
    transform = exp_so3([0.06, 0., 0.])
    assert_allclose(pd_command(r, transform @ omega, desired, omega, feedforward, gain, gain),
                    transform @ feedforward + [0.12, 0., 0.], atol=2e-15)


def test_feedback_improves_perturbed_replay_without_violating_applied_limits():
    plant = dict(inertia_kg_m2=np.diag([1.8, 2.3, 3.1]), control_period_s=.1,
                 truth_substeps_per_interval=4, control_intervals=110,
                 axis_limits_nm=[.12, .1, .08], initial_rotation_vector_rad=[.1, .2, .3])
    ref, _ = slew_hold_truth(plant, dict(angle_deg=30, duration_s=6, torque_ramp_s=.25))
    scenario = dict(initial_error_deg=[6, -4, 3], initial_rate_rad_s=[.025, -.02, .015],
                    disturbance_nm=[.003, -.003, .002])
    config = dict(kp_nm_per_rad=[1.8, 2.3, 3.1], kd_nm_s_per_rad=[3.6, 4.6, 6.2],
                  slew_s=6, settle_band_deg=2, settle_dwell_s=1, settle_deadline_s=3)
    opened, _ = run_case(plant, ref, scenario, config, "feedforward")
    closed, trace = run_case(plant, ref, scenario, config, "feedback")
    assert closed["applied_limit_violations"] == 0
    assert closed["clipped_intervals"] > 0
    assert closed["meets_settling_gate"]
    assert closed["hold_rmse_deg"] < opened["hold_rmse_deg"] / 10
    assert len(trace["time_s"]) == 111
