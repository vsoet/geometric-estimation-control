import pytest

from geometric_estimation.experiments.attitude_closed_loop_evaluation import METHODS, summarize


def test_paired_summary_checks_keys_and_counts_failures():
    rows = []
    for seed in (5, 6):
        for i, method in enumerate(METHODS):
            failed = method == "ukf" and seed == 6
            rows.append(dict(seed=seed, case="case", method=method, failure={"tick": 4} if failed else None,
                             hold_rmse_deg=seed + i, controller_calls=1 if failed else 10,
                             late_decisions=0, solver_fallbacks={}, meets_settling_gate=not failed))
    got = summarize(rows, ["case"], [5, 6])["case"]
    assert got["methods"]["ukf"]["failed"] == 1
    assert got["methods"]["ukf"]["settling_success"] == 1
    assert got["paired"]["ukf_minus_multiplicative"]["hold_rmse_deg"] == dict(n=1, mean=1, ci95=None)
    with pytest.raises(ValueError, match="duplicate"):
        summarize([*rows, rows[0]], ["case"], [5, 6])
