"""Audit the frozen scenario MPC archives from saved traces, not benchmark summaries."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.attitude_sensors import slew_hold_truth

ARMS = ("nominal", "scenario")
LAWS = ("iid", "constant")
ROOT = Path("results/attitude-stochastic-mpc")


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def check(condition, label):
    if not condition:
        raise ValueError(label)


def close(actual, expected, label, atol=1e-10):
    np.testing.assert_allclose(actual, expected, rtol=0, atol=atol, err_msg=label)


def compare_dict(a, b, label):
    check(set(a) == set(b), label + " keys")
    for k in a:
        if isinstance(a[k], dict):
            compare_dict(a[k], b[k], label + "/" + k)
        else:
            close(a[k], b[k], label + "/" + k)


def check_hash(path, expected, mixed):
    raw = path.read_bytes()
    lf = raw.replace(b"\r\n", b"\n")
    normalized = hashlib.sha256(lf).hexdigest()
    if expected in {normalized, hashlib.sha256(raw).hexdigest(),
                    hashlib.sha256(lf.replace(b"\n", b"\r\n")).hexdigest()}:
        return
    # Three original inputs had mixed line endings. The manifest was made from
    # the archived raw bytes before committing the normalized configurations.
    check(mixed.get(path.name) == {"raw_sha256": expected, "lf_sha256": normalized}, str(path))


def audit(root, mixed):
    config = read(root/"config.json")
    progress = read(root/"progress.json")
    trials = read(root/"trials.json")
    published = read(root/"summary.json")
    keys = {(law, seed, arm) for law in LAWS for seed in range(941001, 941013) for arm in ARMS}
    seen = {(r["law"], r["seed"], r["arm"]): r for r in trials}
    check(len(trials) == len(keys) == 48 and set(seen) == keys and
          progress["finished"] and progress["completed"] == progress["total"] == 48, str(root))
    check((root/"report.md").is_file(), "Missing report")
    for name, expected in config["hashes"].items():
        path = Path("configs", name+".json")
        check_hash(path, expected, mixed)
        check(read(path) == config["configs"][name], f"{name} configuration values")
    for name, expected in config["source_hashes"].items():
        path = Path("src/geometric_estimation/experiments", name)
        check_hash(path, expected, {})
    c = config["configs"]
    plant, sensor, base, mpc = (c[n] for n in ("attitude_truth", "attitude_sensors",
                                              "attitude_pointing_baseline", "attitude_mpc"))
    width = np.asarray(config["half_width"])
    paths = np.asarray(config["paths"])
    check(paths.shape == (6, mpc["horizon_steps"], 3), "Scenario path shape")
    close(paths.mean(axis=0), 0, "Scenario mean")
    close(paths[:, 0].T @ paths[:, 0]/6, np.diag(width**2/3), "Scenario covariance")
    close(paths, np.repeat(paths[:, :1], paths.shape[1], axis=1), "Scenario persistence")
    ref, _ = slew_hold_truth(plant, sensor["slew_hold"])
    hz = sensor["gyro_hz"]
    control_count = plant["control_intervals"]
    dt = plant["control_period_s"]
    limits = np.asarray(plant["axis_limits_nm"])
    deadline = mpc["deadline_ms"]
    slew = round(base["slew_s"]*hz)
    dwell = round(base["settle_dwell_s"]*hz)
    ref_rotation = ref.rotation_b_to_i[::sensor["truth_hz"]//hz]

    pair_hashes, stats, timers = {}, {}, {}
    for (law, seed, arm), expected in seen.items():
        name = f"{law}-{seed}-{arm}"
        check(expected["failure"] is None, name + " failed")
        with np.load(root/(name+".npz"), allow_pickle=False) as tr:
            r, w, bias = (tr[k] for k in ("truth_rotation", "truth_rate", "truth_bias"))
            n = len(ref_rotation)
            check(len(r) == len(w) == len(bias) == n, name + " trajectory length")
            close(tr["time_s"], np.arange(n)/hz, name + " time")
            e = np.rad2deg(Rotation.from_matrix(r.transpose(0, 2, 1) @ ref_rotation).magnitude())
            close(e, tr["pointing_error_deg"], name + " angle")
            def rng(key):
                return np.random.Generator(np.random.PCG64(np.random.SeedSequence(seed, spawn_key=(key,))))
            bias_expected = rng(1).standard_normal((n-1, 3))*sensor["bias_increment_std_rad_s"]
            b0 = np.asarray(sensor["initial_bias_mean_rad_s"]) + rng(0).standard_normal(3)*sensor["initial_bias_std_rad_s"]
            close(bias, np.cumsum(np.vstack((b0, bias_expected)), axis=0), name + " bias")
            gyro_noise = rng(2).standard_normal((n, 3))*sensor["gyro_std_rad_s"]
            close(tr["gyro_rad_s"], w+bias+gyro_noise, name + " gyro")
            stride = hz//sensor["orientation_hz"]
            mask = np.arange(n)%stride == 0
            check(np.array_equal(tr["orientation_available"], mask), name + " mask")
            orient = rng(3).standard_normal((n, 3))*sensor["orientation_std_rad"]
            close(tr["orientation_b_to_i"][mask],
                  r[mask] @ Rotation.from_rotvec(orient[mask]).as_matrix(), name + " orientation")
            torque = rng(4).uniform(-1, 1, (1 if law == "constant" else control_count, 3))*width
            close(tr["external_disturbance_nm"], np.broadcast_to(torque, (control_count, 3)),
                  name + " external load", atol=0)
            digest = hashlib.sha256()
            for k in ("external_disturbance_nm", "truth_bias", "orientation_available"):
                digest.update(tr[k].tobytes())
            digest = digest.hexdigest()
            check(digest == expected["input_hash"], name + " input hash")
            previous = pair_hashes.setdefault((law, seed), digest)
            check(digest == previous, name + " matched input")
            applied = tr["applied_nm"]
            check(applied.shape == (control_count, 3), name + " applied sample count")
            close(applied, np.clip(tr["command_nm"], -limits, limits), name + " torque saturation", atol=0)
            windows = np.lib.stride_tricks.sliding_window_view(e[slew:] <= base["settle_band_deg"], dwell+1)
            ok = np.flatnonzero(windows.all(axis=1))
            settled = len(ok) > 0 and ok[0]/hz <= base["settle_deadline_s"]
            row = dict(slew_rmse_deg=float(np.sqrt(np.mean(e[:slew+1]**2))),
                       hold_rmse_deg=float(np.sqrt(np.mean(e[slew:]**2))),
                       terminal_error_deg=float(e[-1]),
                       meets_settling_gate=int(settled),
                       applied_limit_violations=int(np.any(abs(applied)>limits, axis=1).sum()))
            for k, v in row.items():
                close(v, expected[k], name + " " + k)
        log = read(root/(name+"-timing.json"))
        check([r["tick"] for r in log] == list(range(control_count)), name + " timing ticks")
        check(all(np.isfinite([r["solve_ms"], r["decision_ms"]]).all() and
                  0 <= r["solve_ms"] <= r["decision_ms"] for r in log), name + " valid timing")
        stats[law, seed, arm], timers[law, seed, arm] = row, log

    cells = {}
    for i, law in enumerate(LAWS):
        seeds = range(941001, 941013)
        delta = np.array([stats[law, seed, "scenario"]["hold_rmse_deg"] -
                          stats[law, seed, "nominal"]["hold_rmse_deg"] for seed in seeds])
        samples = np.random.default_rng(941101+i).choice(delta, (10000, len(delta)), replace=True)
        cell = dict(successful_pairs=len(delta), paired_hold_change_deg=float(delta.mean()),
                    paired_hold_bootstrap95_deg=np.quantile(samples.mean(axis=1), [0.025, 0.975]).tolist())
        for arm in ARMS:
            rows = [stats[law, seed, arm] for seed in seeds]
            log = [r for seed in seeds for r in timers[law, seed, arm]]
            count = len(rows)
            def timing(field):
                return dict(zip(("median", "p95", "p99", "max"),
                                np.quantile([r[field] for r in log], [0.5, 0.95, 0.99, 1]).tolist()))
            cell[arm] = dict(failed=0, settled=sum(r["meets_settling_gate"] for r in rows),
                             slew_deg=sum(r["slew_rmse_deg"] for r in rows)/count,
                             hold_deg=sum(r["hold_rmse_deg"] for r in rows)/count,
                             limit_violations=sum(r["applied_limit_violations"] for r in rows),
                             decisions=len(log), solve_ms=timing("solve_ms"), decision_ms=timing("decision_ms"),
                             late=sum(r["decision_ms"] > deadline for r in log),
                             fallbacks=dict(Counter(r["fallback"] for r in log if r["fallback"])))
        compare_dict(cell, published[law], law)
        cells[law] = cell
    return config, pair_hashes, stats, cells, progress["elapsed_s"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--original", type=Path, default=ROOT)
    p.add_argument("--replay", type=Path)
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    manifest = args.original / "input-line-endings.json"
    mixed = read(manifest) if manifest.is_file() else {}
    cfg, hashes, rows, cells, elapsed = audit(args.original, mixed)
    result = dict(original=dict(cells=cells, elapsed_s=elapsed), original_pairs=len(hashes))
    if args.replay:
        cfg2, hashes2, rows2, cells2, elapsed2 = audit(args.replay, mixed)
        for key in ("hashes", "source_hashes", "seeds", "strata", "paths"):
            check(cfg[key] == cfg2[key], "Original/replay differ: " + key)
        check(hashes == hashes2, "Original/replay exogenous inputs differ")
        result.update(replay=dict(cells=cells2, elapsed_s=elapsed2), replay_pairs=len(hashes2),
                      config_and_source_hashes_match=True,
                      original_replay_hold_max_change_deg=max(
                          abs(r["hold_rmse_deg"]-rows2[k]["hold_rmse_deg"]) for k,r in rows.items()))
    message = json.dumps(result, ensure_ascii=True, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(message, encoding="utf-8")
    print(message, end="")


if __name__ == "__main__":
    main()
