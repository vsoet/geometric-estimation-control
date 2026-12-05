"""Make paired measurement logs from a saved truth bundle and audit its motion."""

import argparse
from dataclasses import asdict, fields
import hashlib
import io
import json
from pathlib import Path
import re
from tempfile import TemporaryDirectory

import numpy as np
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.torus_demo import _provenance
from geometric_estimation.geometry.so3 import log_so3
from geometric_estimation.models.attitude_sensors import sample_sensors
from geometric_estimation.models.rigid_body import TruthTrajectory, simulate_rigid_body


def motion_envelope(truth, log, inertia):
    """Offline check of the fixed-input midpoint trajectory. Uses hidden torque."""
    j = np.asarray(inertia, dtype=float)
    if j.shape != (3, 3) or not np.array_equal(j, j.T) or not np.isfinite(j).all():
        raise ValueError("inertia must be a finite symmetric matrix")
    eigenvalues = np.linalg.eigvalsh(j)
    if eigenvalues[0] <= 0:
        raise ValueError("inertia must be positive definite")
    h = 1 / log.tick_hz
    w = truth.rate_body_rad_s[:-1]
    lengths = np.diff(np.r_[log.input_tick, log.end_tick])
    if truth.disturbance_body_nm.shape != log.applied_body_nm.shape:
        raise ValueError("disturbance shape differs from the control schedule")
    torque = np.repeat(log.applied_body_nm + truth.disturbance_body_nm, lengths, axis=0)

    def acceleration(rates):
        return np.linalg.solve(j, (torque - np.cross(rates, rates @ j.T)).T).T

    mid = w + .5*h*acceleration(w)
    next_rate = w + h*acceleration(mid)
    next_r = truth.rotation_b_to_i[:-1] @ Rotation.from_rotvec(h*mid).as_matrix()
    rate_defect = float(np.max(np.abs(next_rate - truth.rate_body_rad_s[1:])))
    r_defect = float(np.max(np.abs(next_r - truth.rotation_b_to_i[1:])))
    if not max(rate_defect, r_defect) < 1e-12:
        raise ValueError("truth and inertia do not reproduce the midpoint model within 1e-12")
    speed = np.maximum(np.linalg.norm(w, axis=1), np.linalg.norm(mid, axis=1))
    factor = float((eigenvalues[-1] - eigenvalues[0]) / eigenvalues[0])
    return speed, factor, {"rate_step_max_abs_rad_s": rate_defect, "rotation_step_max_abs": r_defect}


def distinguishability_windows(log, speed, factor):
    """Sufficient local test for each consecutive pair, derived in attitude_sensors.md."""
    gyro_ticks = set(log.gyro_tick)
    rows = []
    for start, stop in zip(log.orientation_tick[:-1], log.orientation_tick[1:]):
        duration = (stop - start) / log.tick_hz
        # Round the empirical speed envelope up to the next milliradian/s.
        m = float(np.ceil(1000 * speed[start:stop].max()) / 1000)
        x = factor * m * duration
        # At overflow-scale exponents the sufficient inequality already fails.
        bound = float((np.expm1(x) + duration*m) / 2) if x < 700 else None
        sufficient = bound is not None and bound < 1
        rows.append({"first_tick": int(start), "last_tick": int(stop), "duration_s": float(duration),
                     "speed_envelope_rad_s": m, "relative_derivative_bound": bound,
                     "rate_sensitivity_lower_bound_s": float(duration*(1-bound)) if sufficient else 0.,
                     "nine_state_condition_met": sufficient and start in gyro_ticks})
    return rows


def audit_window_derivative(truth, log, inertia, row):
    """Central differences of the endpoint's local rotation vector on one saved window."""
    start, stop = row["first_tick"], row["last_tick"]
    interval = np.searchsorted(log.input_tick, np.arange(start, stop), side="right") - 1
    applied = log.applied_body_nm[interval]
    hidden = truth.disturbance_body_nm[interval]
    limits = np.max(np.abs(applied), axis=0)
    duration = row["duration_s"]

    def endpoint_error(delta):
        path = simulate_rigid_body(inertia, truth.rotation_b_to_i[start], truth.rate_body_rad_s[start] + delta,
                                   applied, hidden, limits, 1/log.tick_hz, 1)
        return log_so3(truth.rotation_b_to_i[stop].T @ path.rotation_b_to_i[-1])

    def derivative(step):
        columns = [(endpoint_error(step*axis) - endpoint_error(-step*axis)) / (2*step)
                   for axis in np.eye(3)]
        return np.column_stack(columns) / duration

    coarse = derivative(1e-5)
    fine = derivative(5e-6)
    return {"first_tick": start, "last_tick": stop, "rate_steps_rad_s": [1e-5, 5e-6],
            "relative_derivative_distance_from_identity": float(np.linalg.norm(fine - np.eye(3), 2)),
            "step_halving_change": float(np.linalg.norm(fine - coarse, 2)),
            "relative_singular_values": np.linalg.svd(fine, compute_uv=False).tolist()}


def slew_hold_truth(source_config, specification):
    """Open-loop principal-axis slew with the source plant's inertia, limits and clocks."""
    j = np.asarray(source_config["inertia_kg_m2"])
    if not np.array_equal(j[1:, 0], np.zeros(2)):
        raise ValueError("the slew requires body x to be a principal axis")
    period = source_config["control_period_s"]
    steps = source_config["truth_substeps_per_interval"]
    count = source_config["control_intervals"]
    duration = specification["duration_s"]
    ramp = specification["torque_ramp_s"]
    target = np.deg2rad(specification["angle_deg"])
    n = round(duration/period)
    if (not 0 < n < count or n % 2 or abs(n*period-duration) > 1e-12
            or not 0 < ramp <= duration/4 or not np.isfinite(target)):
        raise ValueError("slew requires two equal half-slews, positive ramps and a hold")
    half = n//2
    k = np.arange(half)
    ramp_fraction = np.minimum(1., (np.minimum(k, k[::-1]) + .5)*period/ramp)
    shape = .5*(1 - np.cos(np.pi*ramp_fraction))
    commands = np.zeros((count, 3))
    commands[:n, 0] = j[0, 0]*target*np.r_[shape, -shape] / (period**2*half*shape.sum())
    limits = source_config["axis_limits_nm"]
    if np.any(np.abs(commands) > limits):
        raise ValueError("slew exceeds the supplied actuator limits")
    r0 = Rotation.from_rotvec(source_config["initial_rotation_vector_rad"]).as_matrix()
    truth = simulate_rigid_body(j, r0, np.zeros(3), commands, np.zeros_like(commands), limits, period, steps)

    # Evaluate the exact quadratic angle on each hold from its initial rate.
    accel = commands[:, 0]/j[0, 0]
    rate = np.r_[0., np.cumsum(period*accel)]
    angle = np.r_[0., np.cumsum(.5*period*(rate[1:] + rate[:-1]))]
    tick = np.arange(len(truth.time_s))
    interval = np.minimum(tick//steps, count-1)
    local_time = (tick - interval*steps)*(period/steps)
    phi = angle[interval] + local_time*rate[interval] + .5*accel[interval]*local_time**2
    analytic_r = r0 @ Rotation.from_rotvec(phi[:, None]*[1, 0, 0]).as_matrix()
    analytic_w = (rate[interval] + accel[interval]*local_time)[:, None]*[1, 0, 0]
    relative = analytic_r.transpose(0, 2, 1) @ truth.rotation_b_to_i
    angle_error = float(Rotation.from_matrix(relative).magnitude().max())
    rate_error = float(np.linalg.norm(analytic_w - truth.rate_body_rad_s, axis=1).max())
    if max(angle_error, rate_error, abs(angle[n] - target), abs(rate[n])) >= 1e-12:
        raise ValueError("principal-axis slew failed its analytic check")
    return truth, {"angle_at_slew_end_deg": float(np.rad2deg(angle[n])),
                   "peak_x_command_nm": float(np.max(np.abs(commands))), "x_limit_nm": float(limits[0]),
                   "hold_max_rate_rad_s": float(np.linalg.norm(truth.rate_body_rad_s[n*steps:], axis=1).max()),
                   "analytic_angle_max_error_rad": angle_error, "analytic_rate_max_error_rad_s": rate_error}


def run(truth_dir, config, output, motion="saved"):
    truth_dir, output = Path(truth_dir), Path(output)
    if output.exists():
        raise FileExistsError(output)
    source = (truth_dir / "truth.npz").read_bytes()
    config_bytes = (truth_dir / "config.json").read_bytes()
    source_config = json.loads(config_bytes)
    source_hash = hashlib.sha256(source).hexdigest()
    slew_metrics = None
    if motion == "saved":
        with np.load(io.BytesIO(source), allow_pickle=False) as data:
            truth = TruthTrajectory(**{f.name: data[f.name] for f in fields(TruthTrajectory)})
    elif motion == "slew-hold":
        truth, slew_metrics = slew_hold_truth(source_config, config["slew_hold"])
        archive = io.BytesIO()
        np.savez_compressed(archive, **asdict(truth))
        source = archive.getvalue()
    else:
        raise ValueError("unknown sensor motion")
    base, bias = sample_sensors(truth, config)
    inertia = source_config["inertia_kg_m2"]
    speed, factor, defects = motion_envelope(truth, base, inertia)
    scenarios = config["orientation_outages_ticks"]
    if not scenarios or not all(re.fullmatch(r"[a-z][a-z0-9_]*", s) for s in scenarios):
        raise ValueError("expected named outage scenarios")
    metrics = {"motion": motion, "template_truth_sha256": source_hash, "slew_hold": slew_metrics,
               "truth_npz_sha256": hashlib.sha256(source).hexdigest(),
               "truth_config_sha256": hashlib.sha256(config_bytes).hexdigest(),
               "rng": "PCG64 / SeedSequence", "source_step_defects": defects,
               "gyro_samples": len(base.gyro_tick), "input_intervals": len(base.input_tick),
               "scheduled_orientations": len(base.orientation_tick), "scenarios": {}}
    all_windows = {}
    audited_windows = {}
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        bundle = Path(temp) / "bundle"
        bundle.mkdir()
        if motion == "slew-hold":
            (bundle / "scoring-truth.npz").write_bytes(source)
        for name, outages in scenarios.items():
            log = base.with_orientation_outages(outages)
            log.save(bundle / f"measurements-{name}.npz")
            rows = distinguishability_windows(log, speed, factor)
            all_windows[name] = rows
            bounds = [r["relative_derivative_bound"] for r in rows]
            first_after = []
            for _, stop in outages:
                after = log.orientation_tick[log.orientation_tick >= stop]
                first_after.append(int(after[0]) if len(after) else None)
            derivative_check = None
            if rows:
                longest = max(rows, key=lambda row: row["duration_s"])
                key = (longest["first_tick"], longest["last_tick"])
                if key not in audited_windows:
                    audited_windows[key] = audit_window_derivative(truth, base, inertia, longest)
                derivative_check = audited_windows[key]
            metrics["scenarios"][name] = {
                "orientation_samples": len(log.orientation_tick),
                "coincident_sensor_ticks": len(np.intersect1d(log.gyro_tick, log.orientation_tick)),
                "first_available_tick_at_or_after_outage_end": first_after,
                "longest_orientation_spacing_s": max((r["duration_s"] for r in rows), default=None),
                "adjacent_orientation_pairs": len(rows),
                "nine_state_condition_count": sum(r["nine_state_condition_met"] for r in rows),
                "max_relative_derivative_bound": max(bounds) if bounds and None not in bounds else None,
                "first_longest_window_finite_difference": derivative_check}
        np.savez_compressed(bundle / "scoring-bias.npz", gyro_tick=base.gyro_tick, bias_body_rad_s=bias)
        for name, contents in [("metrics", metrics), ("config", config), ("window_bounds", all_windows),
                               ("provenance", _provenance(Path(__file__).resolve().parents[3]))]:
            (bundle / f"{name}.json").write_text(json.dumps(contents, indent=2, allow_nan=False) + "\n",
                                                 encoding="utf-8")
        bundle.rename(output)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--truth-dir", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--motion", choices=["saved", "slew-hold"], default="saved")
    args = parser.parse_args()
    metrics = run(args.truth_dir, json.loads(args.config.read_text(encoding="utf-8")), args.output, args.motion)
    print(json.dumps(metrics, indent=2))


if __name__ == "__main__":
    main()
