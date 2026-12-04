from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np
import pytest
from numpy.testing import assert_allclose, assert_array_equal
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.attitude_sensors import (
    audit_window_derivative, distinguishability_windows, motion_envelope, run, slew_hold_truth)
from geometric_estimation.models.attitude_sensors import SensorReplay, sample_sensors
from geometric_estimation.models.rigid_body import simulate_rigid_body


CONFIG = json.loads((Path(__file__).resolve().parents[1] / "configs/attitude_sensors.json").read_text())
R0 = Rotation.from_rotvec([.3, -.2, .4]).as_matrix()
J = np.diag([1.8, 2.3, 3.1])


def plant(w=(.2, 0, 0), disturbance=None, commands=None, inertia=J):
    if commands is None:
        commands = np.zeros((20, 3))
    if disturbance is None:
        disturbance = np.zeros_like(commands)
    return simulate_rigid_body(inertia, R0, w, commands, disturbance, [.1]*3, .05, 20)


def quiet(**changes):
    cfg = dict(CONFIG)
    for name in ("gyro_std_rad_s", "orientation_std_rad", "initial_bias_std_rad_s", "bias_increment_std_rad_s"):
        cfg[name] = [0.]*3
    return dict(cfg, **changes)


def test_noise_free_known_rotation_and_coincident_events():
    path = plant()
    bias0 = [0., .01, -.02]
    log, b = sample_sensors(path, quiet(initial_bias_mean_rad_s=bias0))
    assert_allclose(b, np.tile(bias0, (101, 1)), atol=0, rtol=0)
    assert_allclose(log.gyro_rad_s, np.tile([.2, .01, -.02], (101, 1)), atol=0, rtol=0)
    assert_array_equal(log.orientation_b_to_i, path.rotation_b_to_i[::80])
    spin = Rotation.from_rotvec(log.orientation_tick[:, None]/400 * np.array([.2, 0, 0])).as_matrix()
    assert_allclose(log.orientation_b_to_i, R0 @ spin, atol=4e-14, rtol=0)
    events = list(log.events())
    assert [e.tick for e in events] == list(range(0, 401, 4))
    assert [e.tick for e in events if e.orientation_b_to_i is not None] == list(range(0, 401, 80))
    assert [e.tick for e in events if e.next_applied_body_nm is not None] == list(range(0, 400, 20))
    assert events[-1].time_s == 1 and events[-1].next_applied_body_nm is None


def test_right_noise_and_bias_increments_against_independent_constructions():
    path = plant(w=(.1, .2, -.3))
    cfg = dict(CONFIG, orientation_phase_ticks=3)
    log, b = sample_sensors(path, cfg)
    # The published stream numbering is part of the same-environment replay contract.
    streams = [np.random.Generator(np.random.PCG64(s)) for s in np.random.SeedSequence(cfg["seed"]).spawn(4)]
    expected_bias = [streams[0].normal(cfg["initial_bias_mean_rad_s"], cfg["initial_bias_std_rad_s"])]
    for _ in log.gyro_tick[1:]:
        expected_bias.append(expected_bias[-1] + streams[1].normal(0, cfg["bias_increment_std_rad_s"]))
    assert_array_equal(b, expected_bias)
    g = streams[2].normal(0, cfg["gyro_std_rad_s"], size=log.gyro_rad_s.shape)
    assert_allclose(log.gyro_rad_s, path.rate_body_rad_s[log.gyro_tick] + b + g, atol=1e-15, rtol=0)
    eps = streams[3].normal(0, cfg["orientation_std_rad"], size=(len(log.orientation_tick), 3))
    noisy = path.rotation_b_to_i[log.orientation_tick] @ Rotation.from_rotvec(eps).as_matrix()
    assert_allclose(log.orientation_b_to_i, noisy, atol=3e-15, rtol=0)
    events = list(log.events())
    assert [e.tick for e in events if e.orientation_b_to_i is not None] == list(range(3, 401, 80))
    assert all(e.gyro_rad_s is None for e in events if e.orientation_b_to_i is not None)
    other, other_bias = sample_sensors(path, dict(cfg, orientation_hz=10))
    assert_array_equal(log.gyro_rad_s, other.gyro_rad_s)
    assert_array_equal(b, other_bias)


def test_outages_mask_scheduled_readings_only_and_resume_at_first_eligible_tick():
    path = plant()
    log, _ = sample_sensors(path, CONFIG)
    dropped = log.with_orientation_outages([[79, 160], [150, 163], [399, 401]])
    assert_array_equal(dropped.orientation_tick, [0, 240, 320])
    assert_array_equal(dropped.orientation_b_to_i, log.orientation_b_to_i[[0, 3, 4]])
    assert_array_equal(dropped.gyro_rad_s, log.gyro_rad_s)
    assert_array_equal(dropped.applied_body_nm, path.applied_body_nm)
    assert_array_equal(log.with_orientation_outages([[0, 80]]).orientation_tick, [80, 160, 240, 320, 400])
    dark = log.with_orientation_outages([[0, 401]])
    assert dark.orientation_b_to_i.shape == (0, 3, 3)
    assert all(e.orientation_b_to_i is None for e in dark.events())


def test_command_switch_is_for_next_interval_and_logs_only_clipped_torque():
    path = plant(w=(0, 0, 0), commands=np.array([[.4, 0, 0], [-.4, 0, 0]]))
    log, _ = sample_sensors(path, quiet())
    events = {e.tick: e for e in log.events()}
    assert events[0].gyro_rad_s[0] == 0 and events[0].next_applied_body_nm[0] == .1
    assert events[20].gyro_rad_s[0] == pytest.approx(.1*.05/J[0, 0])
    assert events[20].next_applied_body_nm[0] == -.1
    assert abs(events[40].gyro_rad_s[0]) < 1e-15 and events[40].next_applied_body_nm is None


def test_unknown_disturbance_and_drift_can_conceal_different_rates_and_initial_bias():
    # Each 0.2 s period has two linear ramps +v -> -v -> +v about the first principal axis.
    v = 5e-5
    signs = np.tile([-1, -1, 1, 1], 5)
    d = (J[0, 0]*4*v/.2) * signs[:, None] * [1, 0, 0]
    at_rest = plant(w=(0, 0, 0))
    moving = plant(w=(v, 0, 0), disturbance=d)
    stationary_log, _ = sample_sensors(at_rest, quiet())
    raw, _ = sample_sensors(moving, quiet())
    hidden_bias = -moving.rate_body_rad_s[raw.gyro_tick]
    assert abs(hidden_bias[0, 0]) == v
    assert np.max(abs(d)) < .003
    assert_allclose(raw.gyro_rad_s + hidden_bias, stationary_log.gyro_rad_s, atol=1e-15, rtol=0)
    assert_allclose(raw.orientation_b_to_i, stationary_log.orientation_b_to_i, atol=2e-14, rtol=0)
    assert np.max(abs(moving.rotation_b_to_i - at_rest.rotation_b_to_i)) > 1e-7


def test_constant_rate_short_arc_recovery_and_turn_alias():
    delta = .2
    w = np.array([.18, -.23, .1])
    b = np.array([-.01, .02, 0.])
    r = R0 @ Rotation.from_rotvec(delta*w).as_matrix()
    recovered = Rotation.from_matrix(R0.T @ r).as_rotvec()/delta
    assert_allclose(recovered, w, rtol=0, atol=5e-16)
    assert_allclose((w+b) - recovered, b, rtol=0, atol=5e-16)
    shift = (2*np.pi/delta)*w/np.linalg.norm(w)
    assert_allclose(R0 @ Rotation.from_rotvec(delta*(w+shift)).as_matrix(), r, atol=3e-15, rtol=0)
    assert_allclose((w+shift)+(b-shift), w+b, atol=3e-15, rtol=0)


def test_slew_and_hold_outages_exercise_distinct_physical_motions():
    source = json.loads((Path(__file__).resolve().parents[1]/"configs/attitude_truth.json").read_text())
    path, checks = slew_hold_truth(source, CONFIG["slew_hold"])
    assert 0.11 < checks["peak_x_command_nm"] < source["axis_limits_nm"][0]
    assert_array_equal(path.command_body_nm, path.applied_body_nm)
    assert_array_equal(path.disturbance_body_nm, np.zeros_like(path.applied_body_nm))
    axis_angle = Rotation.from_matrix(path.rotation_b_to_i[0].T @ path.rotation_b_to_i[-1]).as_rotvec()
    assert_allclose(axis_angle, [np.pi/6, 0, 0], rtol=0, atol=1e-13)
    assert np.min(path.rate_body_rad_s[800:1600, 0]) > .05
    assert np.linalg.norm(path.rate_body_rad_s[2400:], axis=1).max() < 1e-13
    assert checks["analytic_angle_max_error_rad"] < 1e-12
    log, _ = sample_sensors(path, CONFIG)
    for name, stop in [("early", 1600), ("late", 5600)]:
        observed = log.with_orientation_outages(CONFIG["orientation_outages_ticks"][name])
        idx = np.searchsorted(observed.orientation_tick, stop)
        assert_array_equal(observed.orientation_tick[idx-1:idx+1], [stop-880, stop])
    with pytest.raises(ValueError, match="exceeds"):
        slew_hold_truth(dict(source, axis_limits_nm=[.09, .10, .08]), CONFIG["slew_hold"])


def test_gyro_is_invariant_under_constant_inertial_frame_rotation():
    path = plant(w=(.3, -.2, .1))
    s = Rotation.from_rotvec([-.5, .2, .4]).as_matrix()
    first, _ = sample_sensors(path, CONFIG)
    second, _ = sample_sensors(replace(path, rotation_b_to_i=s @ path.rotation_b_to_i), CONFIG)
    assert_array_equal(first.gyro_rad_s, second.gyro_rad_s)
    assert_allclose(second.orientation_b_to_i, s @ first.orientation_b_to_i, rtol=0, atol=6e-16)


def test_known_input_local_bound_against_endpoint_differences():
    k = np.arange(20)
    cmds = .12*np.column_stack((np.cos(k/4), np.sin(k/5), np.cos(k/2)))
    path = plant(w=(.24, -.18, .32), commands=cmds)
    base, _ = sample_sensors(path, CONFIG)
    speed, factor, _ = motion_envelope(path, base, J)
    log = base.with_orientation_outages([[80, 320]])
    rows = distinguishability_windows(log, speed, factor)
    row = rows[0]
    assert (row["first_tick"], row["last_tick"]) == (0, 320)
    assert all(r["nine_state_condition_met"] for r in rows)
    check = audit_window_derivative(path, log, J, row)
    assert 0.01 < check["relative_derivative_distance_from_identity"] < row["relative_derivative_bound"]
    assert check["step_halving_change"] < 1e-7
    assert min(check["relative_singular_values"])*row["duration_s"] >= row["rate_sensitivity_lower_bound_s"]
    assert not distinguishability_windows(log, speed*1000, factor)[0]["nine_state_condition_met"]
    shifted, _ = sample_sensors(path, dict(CONFIG, orientation_phase_ticks=1))
    assert not any(r["nine_state_condition_met"] for r in distinguishability_windows(shifted, speed, factor))


def test_runner_roundtrip_pairing_and_estimator_information(tmp_path):
    truth_dir = tmp_path / "truth"
    truth_dir.mkdir()
    path = plant(w=(.2, -.1, .3))
    np.savez_compressed(truth_dir / "truth.npz", **asdict(path))
    (truth_dir / "config.json").write_text(json.dumps({"inertia_kg_m2": J.tolist()}))
    cfg = dict(CONFIG, orientation_outages_ticks={"nominal": [], "early": [[80, 240]]})
    a, b = tmp_path/"a", tmp_path/"b"
    assert run(truth_dir, cfg, a) == run(truth_dir, cfg, b)
    for name in ("measurements-nominal.npz", "measurements-early.npz", "metrics.json",
                 "scoring-bias.npz", "window_bounds.json"):
        assert (a/name).read_bytes() == (b/name).read_bytes()
    with np.load(a/"measurements-early.npz", allow_pickle=False) as data:
        assert set(data.files) == {"schema_version", "tick_hz", "end_tick", "gyro_tick", "gyro_rad_s",
                                   "orientation_tick", "orientation_b_to_i", "input_tick", "applied_body_nm"}
    early = SensorReplay.load(a/"measurements-early.npz")
    nominal = SensorReplay.load(a/"measurements-nominal.npz")
    assert_array_equal(early.gyro_rad_s, nominal.gyro_rad_s)
    assert_array_equal(early.orientation_b_to_i, nominal.orientation_b_to_i[[0, 3, 4, 5]])
    assert len(list(early.events())) == 101
    with pytest.raises(ValueError):
        next(early.events()).gyro_rad_s[0] = 0
    with pytest.raises(FileExistsError):
        run(truth_dir, cfg, a)
    with pytest.raises(ValueError, match="inertia do not reproduce"):
        motion_envelope(path, nominal, np.eye(3))


@pytest.mark.parametrize("changes", [{"gyro_hz": 125}, {"truth_hz": 200}, {"orientation_phase_ticks": 80},
                                    {"gyro_std_rad_s": [-1, 0, 0]}, {"seed": -1}])
def test_invalid_clock_or_noise(changes):
    with pytest.raises(ValueError):
        sample_sensors(plant(), dict(CONFIG, **changes))


def test_reject_misaligned_controls_corrupt_logs_and_invalid_outages(tmp_path):
    path = plant()
    with pytest.raises(ValueError, match="off the truth grid"):
        sample_sensors(replace(path, input_time_s=path.input_time_s + .0005), CONFIG)
    log, _ = sample_sensors(path, CONFIG)
    for intervals in ([[1, 1]], [[-1, 4]], [[0, 402]]):
        with pytest.raises(ValueError):
            log.with_orientation_outages(intervals)
    with pytest.raises(ValueError, match="invalid event ticks"):
        replace(log, gyro_tick=log.gyro_tick[::-1])
    with pytest.raises(ValueError, match="invalid rotation"):
        replace(log, orientation_b_to_i=-log.orientation_b_to_i)
    np.savez(tmp_path/"bad.npz", schema_version=999)
    with pytest.raises(ValueError, match="schema"):
        SensorReplay.load(tmp_path/"bad.npz")
