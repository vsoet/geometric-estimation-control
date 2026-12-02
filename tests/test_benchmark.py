import json
from pathlib import Path
import numpy as np
import pytest
from numpy.testing import assert_array_equal, assert_allclose
from geometric_estimation.experiments.torus_benchmark import run, rng_for, score_trials, paired_intervals, validate_config


def configuration():
    c = json.loads((Path(__file__).resolve().parents[1]/"configs/torus_benchmark.json").read_text())
    c.update(steps=12, bootstrap_resamples=100)
    c["splits"]["smoke"]["trials"] = 3
    return c


def test_paired_saved_replay_and_independent_full_diagonal_equivalence(tmp_path):
    c = configuration()
    a = run(c, tmp_path/"a")
    b = run(c, tmp_path/"b")
    assert a == b
    assert a["total_numerical_failures"] == 0
    with np.load(tmp_path/"a/raw.npz") as x, np.load(tmp_path/"b/raw.npz") as y:
        for key in x.files:
            assert_array_equal(x[key], y[key])
        assert_array_equal(x["estimates"][0, 0], x["estimates"][0, 1])
        assert_array_equal(x["estimates"][0, 2], x["estimates"][0, 3])
        assert_allclose(np.exp(1j*x["measurements"]), np.exp(1j*x["truth"])*np.exp(1j*x["measurement_noise"]), atol=1e-14)
    with pytest.raises(FileExistsError):
        run(c, tmp_path/"a")


def test_trial_stream_domains_and_validation():
    assert_array_equal(rng_for(1, 0, 4, 2).random(10), rng_for(1, 0, 4, 2).random(10))
    assert not np.array_equal(rng_for(1, 0, 4, 2).random(10), rng_for(1, 1, 4, 2).random(10))
    c = configuration()
    c["splits"]["pilot"]["stream_id"] = c["splits"]["smoke"]["stream_id"]
    with pytest.raises(ValueError):
        validate_config(c, "smoke")


def test_failure_penalty_divergence_and_no_time_independence_assumption():
    c = configuration()
    truth = np.zeros((3, 8, 2))
    estimates = truth.copy()
    estimates[0, :5, 0] = 2
    estimates[1] = np.nan
    covariance = np.tile(np.eye(2), (8, 1, 1))
    raw, summary = score_trials(truth, estimates, covariance, np.array([-1, 2, -1]), np.zeros(3), c)
    assert raw["diverged_completed"].tolist() == [True, False, False]
    assert raw["score_rad"][1] == np.pi
    assert np.isnan(raw["rmse_rad"][1])
    assert summary["numerical_failures"] == 1
    assert summary["diverged_completed_trials"] == 1
    assert summary["mean_all_trial_score_rad"] == raw["score_rad"].mean()


def test_paired_intervals_preserve_exact_pairing():
    common = np.linspace(.1, .8, 50)
    scores = np.array([common, common+.1, common+.2, common+.3])
    intervals = paired_intervals(scores, np.random.default_rng(9), 500, .05, 8)
    assert_allclose(intervals[0]["paired_percentile_bootstrap_interval_rad"], [.2, .2], atol=1e-14)
    assert_allclose(intervals[2]["paired_percentile_bootstrap_interval_rad"], [.1, .1], atol=1e-14)
    assert intervals[0]["resampling_unit"] == "paired independent trial"
