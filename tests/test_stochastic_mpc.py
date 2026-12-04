import numpy as np

from geometric_estimation.experiments.attitude_closed_loop import streams
from geometric_estimation.experiments.attitude_stochastic_mpc import paths


def test_disturbance_path_moments():
    width = np.array([0.018, 0.018, 0.012])
    d = paths(width, 24)
    assert d.shape == (6, 24, 3)
    np.testing.assert_allclose(d.mean(axis=0), 0, atol=1e-16)
    np.testing.assert_allclose(d[:, 0].T @ d[:, 0] / 6, np.diag(width**2/3))
    np.testing.assert_array_equal(d, np.repeat(d[:, :1], 24, axis=1))


def test_disturbance_laws_and_common_noise():
    s = dict(initial_bias_mean_rad_s=[0, 0, 0], initial_bias_std_rad_s=1,
             bias_increment_std_rad_s=[1, 1, 1], gyro_std_rad_s=1, orientation_std_rad=1)
    case = dict(bias_multiplier=1, disturbance_half_width_nm=[1, 2, 3])
    iid = streams(941001, 11, 10, s, case)
    fixed = streams(941001, 11, 10, s, dict(case, disturbance_temporal_model="constant"))
    for a, b in zip(iid[:3], fixed[:3]):
        np.testing.assert_array_equal(a, b)
    np.testing.assert_array_equal(fixed[3], np.repeat(iid[3][:1], 10, axis=0))
    assert not np.array_equal(iid[3], fixed[3])
