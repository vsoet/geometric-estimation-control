"""Check the saved Step 9 packet independently of its runner's report."""
import argparse
import hashlib
from pathlib import Path

import numpy as np

from geometric_estimation.experiments.attitude_closed_loop import streams
from geometric_estimation.experiments.attitude_load_sensitivity import LAWS, SPLITS, paired_summary
from geometric_estimation.experiments.persistent_load_diagnosis import digest, read
from geometric_estimation.experiments.attitude_ukf import recovery


def audit(root):
    run, rows, summary = [read(root/name) for name in ("config.json","trials.json","summary.json")]
    progress = read(root/"progress.json")
    actual_jobs = [[r[k] for k in ("split","seed","law","mode","arm")] for r in rows]
    assert progress["finished"] and progress["completed"] == progress["total"] == len(rows)
    assert len({tuple(job) for job in actual_jobs}) == len(rows)
    assert actual_jobs == run["jobs"] and run["splits"] == SPLITS
    assert set(SPLITS["dev"]).isdisjoint(SPLITS["heldout"])
    assert run["source_sha256"] == hashlib.sha256(Path(__file__).with_name("attitude_load_sensitivity.py").read_bytes()).hexdigest()
    cfg = run["archive"]["configs"]
    plant, sensors, baseline, protocol = (cfg[key] for key in
        ("attitude_truth","attitude_sensors","attitude_pointing_baseline","attitude_closed_loop"))
    count, hz = plant["control_intervals"], sensors["gyro_hz"]
    samples = 1 + count * round(plant["control_period_s"]*hz)
    slew = round(baseline["slew_s"]*hz)
    limits = np.asarray(plant["axis_limits_nm"])
    checked = 0
    for row in rows:
        split,seed,law,mode,arm = (row[k] for k in ("split","seed","law","mode","arm"))
        key = f"{split}-{seed}-{law}-{mode}-{arm}"
        timing = read(root/(key+"-solver.json"))
        if row["failure"] is not None:
            assert not (root/(key+".npz")).exists()
            continue
        case = dict(protocol["scenarios"]["nominal_sensor"],
                    disturbance_temporal_model=law, disturbance_half_width_nm=run["archive"]["half_width"])
        b,_,_,d = streams(seed,samples,count,sensors,case)
        with np.load(root/(key+".npz"),allow_pickle=False) as a:
            assert digest(a) == row["input_hash"]
            np.testing.assert_array_equal(a["truth_bias"], b)
            np.testing.assert_array_equal(a["external_disturbance_nm"], d)
            np.testing.assert_array_equal(a["time_s"], np.arange(samples)/hz)
            mask = np.arange(samples) % (hz//sensors["orientation_hz"]) == 0
            if case["outage_s"]:
                start,end = [round(t*hz) for t in case["outage_s"]]
                mask[start:end] = False
            np.testing.assert_array_equal(a["orientation_available"],mask)
            err = a["pointing_error_deg"]
            assert np.isclose(np.sqrt(np.mean(err[slew:]**2)), row["hold_rmse_deg"], atol=1e-12)
            elapsed = recovery(np.arange(samples),err,slew,hz,baseline["settle_band_deg"],baseline["settle_dwell_s"])
            assert row["meets_settling_gate"] == (elapsed is not None and elapsed <= baseline["settle_deadline_s"])
            assert row["applied_limit_violations"] == np.any(np.abs(a["applied_nm"]) > limits,axis=1).sum()
            assert len(timing) == count
            assert row["fallback_fraction"] == sum(r["fallback"] is not None for r in timing)/count
            assert np.isclose(row["solve_p95_ms"],np.percentile([r["solve_ms"] for r in timing],95),atol=1e-12)
        checked += 1
    assert summary == paired_summary(rows)
    return checked, len(rows)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    args = cli.parse_args()
    checked,total = audit(args.output)
    print(f"Reconstructed pairing, metrics and decision; {checked}/{total} successful trajectory packets verified.")
