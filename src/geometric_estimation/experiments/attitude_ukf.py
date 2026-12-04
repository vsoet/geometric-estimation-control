"""Paired attitude benchmark on immutable replays, with whole-trial summaries."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import t

from geometric_estimation.experiments.attitude_ekf import file_hash, replay, score, timings, write_json
from geometric_estimation.filters.attitude import METHODS
from geometric_estimation.models.attitude_sensors import SensorReplay, sample_sensors
from geometric_estimation.models.rigid_body import TruthTrajectory


FILTERS = (*METHODS, "ukf")
ATTITUDE = "penalized_attitude_rmse_deg"


def recovery(ticks, errors_deg, return_tick, hz, band_deg, dwell_s):
    """Elapsed time to the first observed run spanning the full dwell on the gyro grid."""
    first = None
    for tick, err in zip(ticks, errors_deg, strict=True):
        if tick < return_tick or err > band_deg:
            first = None
        elif first is None:
            first = tick
        if first is not None and (tick - first) / hz >= dwell_s:
            return float((first - return_tick) / hz)
    return None


def evaluate(log, config, truth, bias, bench, outage_end):
    rows = {}
    for method in FILTERS:
        arrays, info = replay(log, config, method)
        row = {**info, ATTITUDE: 180., "recovery_s": None}
        if info["failure"] is None:
            row.update(score(arrays, truth, bias, log))
            row[ATTITUDE] = float(np.rad2deg(row["attitude_rmse_rad"]))
            if outage_end is not None:
                i = np.searchsorted(arrays["tick"], log.gyro_tick)
                rel = arrays["rotation"][i].transpose(0, 2, 1) @ truth["rotation_b_to_i"][log.gyro_tick]
                row["recovery_s"] = recovery(log.gyro_tick, np.rad2deg(Rotation.from_matrix(rel).magnitude()),
                                             outage_end, log.tick_hz, bench["recovery_band_deg"],
                                             bench["recovery_dwell_s"])
        if outage_end is not None:
            row["capped_recovery_s"] = (row["recovery_s"] if row["recovery_s"] is not None
                                        else (log.end_tick - outage_end) / log.tick_hz)
        rows[method] = row
    return rows


def read_config(root, name):
    return json.loads((root / "configs" / (name + ".json")).read_text())


def verified_truth(root, motion):
    folder = root / "results" / ("sensors-" + motion)
    path = folder / "scoring-truth.npz" if motion == "slew-hold" else root / "results/attitude-pilot/truth.npz"
    if file_hash(path) != json.loads((folder / "metrics.json").read_text())["truth_npz_sha256"]:
        raise ValueError("scoring truth disagrees with the saved sensor manifest")
    with np.load(path, allow_pickle=False) as archive:
        return dict(archive)


def saved_cases(root, output):
    config, bench = read_config(root, "attitude_ekf"), read_config(root, "attitude_ukf_benchmark")
    cases = {}
    for motion in ("saved", "slew-hold"):
        folder = root / "results" / ("sensors-" + motion)
        truth = verified_truth(root, motion)
        with np.load(folder / "scoring-bias.npz", allow_pickle=False) as bias:
            for schedule in ("nominal", "early", "late"):
                path = folder / f"measurements-{schedule}.npz"
                log = SensorReplay.load(path)
                intervals = read_config(root, "attitude_sensors")["orientation_outages_ticks"][schedule]
                end = intervals[0][1] if intervals else None
                cases[f"{motion}-{schedule}"] = {
                    "measurement_sha256": file_hash(path),
                    "methods": evaluate(log, config, truth, bias, bench, end)}
    write_json(output / "saved.json", cases)


def trial(root, seed, archive_dir):
    bench = read_config(root, "attitude_ukf_benchmark")
    config = read_config(root, "attitude_ekf")
    sensors = dict(read_config(root, "attitude_sensors"), seed=seed)
    truth = verified_truth(root, "slew-hold")
    path = TruthTrajectory(**truth)
    base, bias = sample_sensors(path, sensors)
    mismatched, mismatch_bias = sample_sensors(path, dict(sensors, bias_increment_std_rad_s=(
        bench["bias_drift_multiplier"] * np.asarray(sensors["bias_increment_std_rad_s"])).tolist()))
    axis_rng = np.random.Generator(np.random.PCG64(np.random.SeedSequence(seed, spawn_key=(4,))))
    axis = axis_rng.standard_normal(3)
    initial = Rotation.from_matrix(path.rotation_b_to_i[0]) * Rotation.from_rotvec(
        np.deg2rad(bench["large_initial_right_error_deg"]) * axis / np.linalg.norm(axis))
    rows = []
    # Save once, reload once, then give exactly that immutable archive to all three methods.
    archive = TemporaryDirectory() if archive_dir is None else nullcontext(Path(archive_dir) / str(seed))
    with archive as temp:
        folder = Path(temp)
        folder.mkdir(exist_ok=True)
        cache = {}
        for condition in bench["conditions"]:
            key = "nominal" if condition == "large_initial" else condition
            schedule = {"slew_outage": "early", "hold_outage": "late"}.get(condition, "nominal")
            intervals = sensors["orientation_outages_ticks"][schedule]
            if key not in cache:
                log = mismatched if condition == "bias_mismatch" else base.with_orientation_outages(intervals)
                filename = folder / (key + ".npz")
                log.save(filename)
                cache[key] = SensorReplay.load(filename), file_hash(filename)
            log, digest = cache[key]
            prior = dict(config, prior_rotation_vector_rad=initial.as_rotvec().tolist()) if condition == "large_initial" else config
            bias_truth = {"gyro_tick": log.gyro_tick,
                          "bias_body_rad_s": mismatch_bias if condition == "bias_mismatch" else bias}
            methods = evaluate(log, prior, truth, bias_truth, bench, intervals[0][1] if intervals else None)
            rows.append({"seed": seed, "condition": condition, "measurement_sha256": digest, "methods": methods})
    return rows


def interval(values):
    x = np.asarray(values, dtype=float)
    if not len(x):
        return {"n": 0, "mean": None, "ci95": None}
    mean = float(np.mean(x))
    ci = None
    if len(x) > 1:
        radius = float(t.ppf(.975, len(x) - 1) * x.std(ddof=1) / np.sqrt(len(x)))
        ci = [mean - radius, mean + radius]
    return {"n": len(x), "mean": mean, "ci95": ci}


def summarize(rows, conditions):
    summary = {}
    for condition in conditions:
        cases = [r["methods"] for r in rows if r["condition"] == condition]
        if not cases:
            raise ValueError(f"no trials for {condition}")
        metrics = [ATTITUDE, "attitude_p95_rad", "attitude_max_rad", "rate_rmse_rad_s", "bias_rmse_rad_s",
                   "mean_nees", "fraction_inside_95pct_local_ellipsoid"]
        outage = "capped_recovery_s" in cases[0]["ukf"]
        if outage:
            metrics.append("capped_recovery_s")
        methods = {}
        for m in FILTERS:
            complete = sum(c[m]["failure"] is None for c in cases)
            methods[m] = {"failures": len(cases) - complete,
                          "no_failure_one_sided_95pct_upper": -np.expm1(np.log(.05) / len(cases))
                          if complete == len(cases) else None,
                          "outage_unrecovered": sum(c[m]["recovery_s"] is None for c in cases) if outage else None,
                          **{k: interval([c[m][k] for c in cases if k in c[m]]) for k in metrics}}
        pairs = {}
        for first, second in (("ukf", "multiplicative"), ("ukf", "coordinate"), ("coordinate", "multiplicative")):
            pairs[first + "_minus_" + second] = {
                k: interval([c[first][k] - c[second][k] for c in cases if k in c[first] and k in c[second]])
                for k in metrics}
        summary[condition] = {"paired_trials": len(cases), "methods": methods, "paired": pairs}
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["pilot", "evaluation", "saved", "timing"])
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--keep-logs", action="store_true")
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    bench, start = read_config(root, "attitude_ukf_benchmark"), perf_counter()
    if args.phase == "saved":
        saved_cases(root, output)
    elif args.phase == "timing":
        log = SensorReplay.load(root / "results/sensors-saved/measurements-nominal.npz")
        write_json(output / "timing.json", timings(log, read_config(root, "attitude_ekf"), FILTERS))
    else:
        seeds = (bench["pilot_seeds"] if args.phase == "pilot" else
                 range(bench["evaluation_seed_start"], bench["evaluation_seed_start"] + bench["evaluation_trials"]))
        archives = output / "logs" if args.keep_logs else None
        if archives:
            archives.mkdir()
        rows = []
        with ProcessPoolExecutor(max_workers=args.workers) as executor, (output / "trials.jsonl").open(
                "x", encoding="utf-8", newline="\n") as stream:
            blocks = executor.map(trial, [root] * len(seeds), seeds, [archives] * len(seeds))
            for block in blocks:
                for row in block:
                    stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
                stream.flush()
                rows.extend(block)
        write_json(output / "summary.json", summarize(rows, bench["conditions"]))
    metadata = {name: hashlib.sha256(json.dumps(read_config(root, name), sort_keys=True).encode()).hexdigest()
                for name in ("attitude_ukf_benchmark", "attitude_ekf", "attitude_sensors")}
    write_json(output / "run.json", {"phase": args.phase, "workers": args.workers,
                                     "elapsed_s": perf_counter() - start, "config_sha256": metadata})


if __name__ == "__main__":
    main()
