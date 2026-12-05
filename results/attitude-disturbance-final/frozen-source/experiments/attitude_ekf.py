"""Run both EKFs on paired archived observations; load truth exclusively for scoring."""

import argparse
import hashlib
from itertools import islice
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter_ns

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from geometric_estimation.experiments.attitude_ekf_checks import audit
from geometric_estimation.experiments.torus_demo import _provenance
from geometric_estimation.filters.attitude import AttitudeEKF, FilterFailure, METHODS
from geometric_estimation.filters.attitude_ukf import AttitudeUKF
from geometric_estimation.models.attitude_sensors import SensorReplay


def replay(log, config, method, *, timing=None, limit=None, store=True):
    ekf = AttitudeUKF(config) if method == "ukf" else AttitudeEKF(method, config)
    ticks, attitudes, rates, biases, covariances = [], [], [], [], []
    previous_tick, torque, failure = 0, None, None
    for event in islice(log.events(), limit):
        stage = "prediction"
        try:
            before = perf_counter_ns() if timing is not None else 0
            if event.tick != previous_tick:
                h = (event.tick-previous_tick)/log.tick_hz
                ekf.predict(torque, h, bias_tick=event.gyro_rad_s is not None)
            middle = perf_counter_ns() if timing is not None else 0
            stage = "measurement update"
            ekf.update(event.gyro_rad_s, event.orientation_b_to_i)
            if timing is not None:
                end = perf_counter_ns()
                if event.tick != previous_tick:
                    timing["prediction"].append(middle-before)
                if event.gyro_rad_s is not None or event.orientation_b_to_i is not None:
                    kind = "gyro" if event.orientation_b_to_i is None else "orientation"
                    if event.gyro_rad_s is not None and event.orientation_b_to_i is not None:
                        kind = "joint"
                    timing[kind].append(end-middle)
                timing["combined"].append(end-before)
            if store:
                stage = "posterior output"
                rotation = ekf.mean.rotation()
                if (not np.isfinite(np.r_[ekf.mean.rate, ekf.mean.bias, rotation.ravel()]).all()
                        or np.linalg.norm(rotation.T@rotation-np.eye(3)) > 1e-12
                        or abs(np.linalg.det(rotation)-1) > 1e-12):
                    raise FilterFailure("invalid physical posterior")
                covariance = ekf.body_covariance()
                ticks.append(event.tick)
                attitudes.append(rotation)
                rates.append(ekf.mean.rate)
                biases.append(ekf.mean.bias)
                covariances.append(covariance)
        except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
            failure = {"tick": event.tick, "time_s": event.time_s, "stage": stage, "reason": str(exc)}
            break
        if event.next_applied_body_nm is not None:
            torque = event.next_applied_body_nm
        previous_tick = event.tick
    arrays = {"tick": np.array(ticks, dtype=int), "rotation": np.asarray(attitudes).reshape(-1, 3, 3),
              "rate": np.asarray(rates).reshape(-1, 3), "bias": np.asarray(biases).reshape(-1, 3),
              "body_covariance": np.asarray(covariances).reshape(-1, 9, 9)}
    return arrays, {"failure": failure, "posterior_events": len(ticks), "shadow_switches": ekf.switches}


def _rms(norm):
    return float(np.sqrt(np.mean(norm**2)))


def score(arrays, truth, bias, log):
    # Gyro ticks have ground-truth bias. A run that stopped early is never scored as complete.
    pos = np.searchsorted(arrays["tick"], log.gyro_tick)
    ticks = arrays["tick"][pos]
    if not np.array_equal(ticks, log.gyro_tick) or not np.array_equal(ticks, bias["gyro_tick"]):
        raise ValueError("scoring clocks differ")
    if not np.allclose(truth["time_s"][ticks], ticks/log.tick_hz, rtol=0, atol=1e-12):
        raise ValueError("state truth clock differs from replay")
    relative = arrays["rotation"][pos].transpose(0, 2, 1) @ truth["rotation_b_to_i"][ticks]
    angle = Rotation.from_matrix(relative).as_rotvec()
    rate = truth["rate_body_rad_s"][ticks] - arrays["rate"][pos]
    drift = bias["bias_body_rad_s"] - arrays["bias"][pos]
    errors = np.column_stack((angle, rate, drift))
    covariance = arrays["body_covariance"][pos]
    solved = np.linalg.solve(covariance, errors[:, :, None])[:, :, 0]
    nees = np.einsum("ij,ij->i", errors, solved)
    angle_norm, rate_norm, bias_norm = [np.linalg.norm(e, axis=1) for e in (angle, rate, drift)]
    return {"scored_ticks": len(ticks), "attitude_rmse_rad": _rms(angle_norm),
            "attitude_p95_rad": float(np.percentile(angle_norm, 95)),
            "attitude_max_rad": float(angle_norm.max()), "rate_rmse_rad_s": _rms(rate_norm),
            "bias_rmse_rad_s": _rms(bias_norm), "mean_nees": float(nees.mean()),
            "fraction_inside_95pct_local_ellipsoid": float(np.mean(nees <= chi2.ppf(.95, 9))),
            "min_body_covariance_eigenvalue": float(np.linalg.eigvalsh(covariance).min()),
            "max_body_covariance_asymmetry": float(abs(covariance-covariance.transpose(0, 2, 1)).max())}


def timings(log, config, methods=METHODS):
    result = {}
    for method in methods:
        _, warm = replay(log, config, method, limit=200, store=False)
        elapsed = {name: [] for name in ("prediction", "gyro", "orientation", "joint", "combined")}
        _, measured = replay(log, config, method, timing=elapsed, store=False)
        if warm["failure"] or measured["failure"]:
            raise RuntimeError(f"timing replay failed: {warm['failure'] or measured['failure']}")
        result[method] = {}
        for phase, ns in elapsed.items():
            if ns:
                ms = np.asarray(ns)/1e6
                result[method][phase] = dict(zip(("median_ms", "p95_ms", "p99_ms"), np.percentile(ms, [50,95,99])))
                result[method][phase].update(calls=len(ns), max_ms=float(ms.max()),
                                             above_1ms=int(sum(ms > 1)), above_10ms=int(sum(ms > 10)))
    return result


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def file_hash(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _table(metrics):
    lines = ["# Paired attitude EKF pilot", "",
             "Post-update RMSE over gyro ticks, in degrees for attitude and rad/s for rate and bias.", "",
             "| Motion and log | Filter | Attitude | Rate | Bias | Failed |",
             "|---|---|---:|---:|---:|---|"]
    for key, case in metrics.items():
        for method in METHODS:
            info = case[method]
            if info["failure"]:
                lines.append(f"| {key} | {method} | — | — | — | {info['failure']} |")
            else:
                s = info["scores"]
                lines.append(f"| {key} | {method} | {np.rad2deg(s['attitude_rmse_rad']):.7f} | "
                             f"{s['rate_rmse_rad_s']:.8f} | {s['bias_rmse_rad_s']:.8f} | no |")
    return "\n".join(lines)+"\n"


def run(config, data_dir, output, *, measure_time=False):
    data_dir, output = Path(data_dir), Path(output)
    if output.exists():
        raise FileExistsError(output)
    checks = audit()
    for row in checks:
        if (not all(row[key] < 3e-8 for key in ("prediction_max_abs", "observation_max_abs", "reset_max_abs"))
                or not row["reset_covariance_max_abs"] < 2e-10):
            raise AssertionError(f"finite-difference audit failed: {row}")
    output.parent.mkdir(exist_ok=True, parents=True)
    metrics = {}
    with TemporaryDirectory(dir=output.parent) as temp:
        bundle = Path(temp)/"bundle"
        bundle.mkdir()
        for motion in ("saved", "slew-hold"):
            folder = data_dir/f"sensors-{motion}"
            source = (data_dir/"attitude-pilot"/"truth.npz" if motion == "saved" else folder/"scoring-truth.npz")
            truth_hash = file_hash(source)
            if truth_hash != json.loads((folder/"metrics.json").read_text())["truth_npz_sha256"]:
                raise ValueError(f"wrong scoring truth for {motion}")
            bias_path = folder/"scoring-bias.npz"
            bias_hash = file_hash(bias_path)
            with np.load(source, allow_pickle=False) as truth, np.load(bias_path, allow_pickle=False) as bias:
                for schedule in ("nominal", "early", "late"):
                    key = f"{motion}-{schedule}"
                    path = folder/f"measurements-{schedule}.npz"
                    log = SensorReplay.load(path)
                    case = {"measurement_sha256": file_hash(path), "truth_sha256": truth_hash,
                            "bias_sha256": bias_hash}
                    for method in METHODS:
                        arrays, info = replay(log, config, method)
                        if info["failure"] is None:
                            info["scores"] = score(arrays, truth, bias, log)
                        case[method] = info
                        np.savez_compressed(bundle/f"{key}-{method}.npz", **arrays)
                    if all(case[m]["failure"] is None for m in METHODS):
                        c, m = [case[method]["scores"] for method in METHODS]
                        case["coordinate_minus_multiplicative"] = {k: c[k]-m[k] for k in
                            ("attitude_rmse_rad", "rate_rmse_rad_s", "bias_rmse_rad_s")}
                    metrics[key] = case
        if measure_time:
            log = SensorReplay.load(data_dir/"sensors-saved"/"measurements-nominal.npz")
            write_json(bundle/"timing.json", timings(log, config))
        write_json(bundle/"config.json", config)
        write_json(bundle/"jacobian_checks.json", checks)
        write_json(bundle/"metrics.json", metrics)
        provenance = _provenance(Path(__file__).resolve().parents[3])
        provenance["bit_generator"] = None  # Replay and filtering use no random draws.
        write_json(bundle/"provenance.json", provenance)
        (bundle/"report.md").write_text(_table(metrics), encoding="utf-8")
        bundle.rename(output)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--data-dir", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--timing", action="store_true")
    args = parser.parse_args()
    results = run(json.loads(args.config.read_text()), args.data_dir, args.output, measure_time=args.timing)
    print(_table(results))
    if any(case[m]["failure"] for case in results.values() for m in METHODS):
        parser.exit(1, "A filter stopped early. See metrics.json for the event and reason.\n")


if __name__ == "__main__":
    main()
