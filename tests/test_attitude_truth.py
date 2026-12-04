import json
from pathlib import Path

import numpy as np
from numpy.testing import assert_array_equal
import pytest
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.attitude_truth import _errors, momentum_reference, run, sampled_inputs


CONFIG = Path(__file__).resolve().parents[1] / "configs/attitude_truth.json"


def test_metric_resolves_tiny_angles_and_half_turn():
    for angle in (2e-13, .21, np.pi):
        r = Rotation.from_rotvec([[0., angle, 0.]]).as_matrix()
        stats = _errors(np.eye(3)[None], [[0., 0., 0.]], r, np.array([[3., 4., 0.]]))
        assert stats["attitude_max_rad"] == pytest.approx(angle, rel=2e-15, abs=0)
        assert stats["rate_rms_rad_s"] == 5


def test_momentum_reference_against_accelerating_principal_axis():
    r0 = Rotation.from_rotvec([.4, -.2, .13]).as_matrix()
    j = np.diag([1.8, 2.3, 3.1])
    w0 = np.array([.1, 0, 0])
    torque = np.tile([.9, 0, 0], (10, 1))
    r, w = momentum_reference(j, r0, w0, torque, .1, 4)
    t = np.arange(41) / 40
    reference = r0 @ Rotation.from_rotvec((.1*t + .25*t*t)[:, None] * [1., 0., 0.]).as_matrix()
    np.testing.assert_allclose(r, reference, rtol=0, atol=2e-13)
    np.testing.assert_allclose(w, (.1 + .5*t)[:, None] * [1., 0., 0.], rtol=0, atol=2e-13)


def test_paired_refinement_budgets_and_saved_replay(tmp_path):
    config = json.loads(CONFIG.read_text())
    config["control_intervals"] = 40
    paths = [tmp_path / "a", tmp_path / "b"]
    first, second = [run(config, p) for p in paths]
    assert first == second
    assert first["error_budgets_passed"] and first["group_checks_passed"]
    rows = first["versus_reference_on_audit_grid"]
    for field in ("attitude_rms_rad", "rate_rms_rad_s"):
        for coarse, finer in zip(rows, rows[1:]):
            assert 3.8 < coarse[field] / finer[field] < 4.2
    with np.load(paths[0] / "truth.npz", allow_pickle=False) as a, np.load(paths[1] / "truth.npz") as b:
        for name in a.files:
            assert_array_equal(a[name], b[name])
        assert len(a["rotation_b_to_i"]) == first["saved_states"] == 801
        assert len(a["applied_body_nm"]) == 40
        assert_array_equal(a["time_s"][:-1:20], a["input_time_s"])
    assert first == json.loads((paths[0] / "metrics.json").read_text())
    assert config == json.loads((paths[0] / "config.json").read_text())
    assert (paths[0] / "diagnostic.png").stat().st_size > 0
    with pytest.raises(FileExistsError):
        run(config, paths[0])


def test_rng_operates_only_on_disturbances_and_at_fixed_input_ticks():
    config = json.loads(CONFIG.read_text())
    cmd, disturbance = sampled_inputs(config)
    other_cmd, other_d = sampled_inputs(dict(config, seed=config["seed"] + 1))
    assert_array_equal(cmd, other_cmd)
    assert not np.array_equal(disturbance, other_d)
    _, repeat = sampled_inputs(dict(config, truth_substeps_per_interval=40))
    assert_array_equal(disturbance, repeat)
    assert np.all(np.abs(disturbance) <= config["disturbance_half_width_nm"])


def test_failed_budget_is_recorded(tmp_path):
    config = dict(json.loads(CONFIG.read_text()), control_intervals=2, max_attitude_difference_rad=1e-20)
    assert not run(config, tmp_path / "failed")["error_budgets_passed"]
