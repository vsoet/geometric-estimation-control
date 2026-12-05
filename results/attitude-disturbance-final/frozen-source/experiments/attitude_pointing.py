"""Exact-state, simulation-only pointing baseline for the shared slew and hold."""
import argparse
import json
from pathlib import Path

import numpy as np

from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.geometry.so3 import exp_so3, log_so3
from geometric_estimation.models.rigid_body import simulate_rigid_body


def pd_command(rotation, rate, desired_rotation, desired_rate, feedforward, kp, kd):
    """Return a body-frame request; the simulated actuator enforces limits."""
    relative = rotation.T @ desired_rotation
    return relative @ feedforward + kp * log_so3(relative) + kd * (relative @ desired_rate - rate)


def run_case(plant, reference, scenario, config, method, refinement=1, *, controller=None):
    steps = plant["truth_substeps_per_interval"] * refinement
    source_steps = plant["truth_substeps_per_interval"]
    period = plant["control_period_s"]
    count = plant["control_intervals"]
    limits = np.asarray(plant["axis_limits_nm"])
    if method not in ("feedforward", "feedback"):
        raise ValueError("unknown controller")
    kp, kd = np.asarray(config["kp_nm_per_rad"]), np.asarray(config["kd_nm_s_per_rad"])
    rotation = reference.rotation_b_to_i[0] @ exp_so3(np.deg2rad(scenario["initial_error_deg"]))
    rate = np.asarray(scenario["initial_rate_rad_s"])
    disturbance = np.asarray(scenario["disturbance_nm"])
    rotations, rates, commands, applied = [rotation], [rate], [], []
    for k in range(count):
        j = k * source_steps
        command = reference.applied_body_nm[k]
        if controller is not None:
            command = controller(k, rotation, rate)
        elif method == "feedback":
            command = pd_command(rotation, rate, reference.rotation_b_to_i[j],
                                 reference.rate_body_rad_s[j], command, kp, kd)
        piece = simulate_rigid_body(plant["inertia_kg_m2"], rotation, rate, [command],
                                    [disturbance], limits, period, steps)
        rotation, rate = piece.rotation_b_to_i[-1], piece.rate_body_rad_s[-1]
        rotations.append(rotation)
        rates.append(rate)
        commands.append(command)
        applied.append(piece.applied_body_nm[0])
    rotation = np.asarray(rotations)
    time = np.arange(count + 1) * period
    ref = reference.rotation_b_to_i[::source_steps]
    error = np.rad2deg(np.linalg.norm([log_so3(a.T @ b) for a, b in zip(rotation, ref, strict=True)], axis=1))
    commands, applied = np.asarray(commands), np.asarray(applied)
    slew = round(config["slew_s"] / period)
    dwell_ticks = round(config["settle_dwell_s"] / period)
    within = error <= config["settle_band_deg"]
    settled = next((float(time[k]-time[slew]) for k in range(slew, count-dwell_ticks+1)
                    if within[k:k+dwell_ticks+1].all()), None)
    report = {
        "slew_rmse_deg": float(np.sqrt(np.mean(error[:slew+1] ** 2))),
        "hold_rmse_deg": float(np.sqrt(np.mean(error[slew:] ** 2))),
        "max_error_deg": float(error.max()),
        "terminal_error_deg": float(error[-1]),
        "settle_after_slew_s": settled,
        "meets_settling_gate": settled is not None and settled <= config["settle_deadline_s"],
        "clipped_intervals": int(np.any(np.abs(commands) > limits, axis=1).sum()),
        "applied_limit_violations": int(np.any(np.abs(applied) > limits, axis=1).sum()),
        "effort_nm2_s": float(period * np.sum(applied ** 2)),
    }
    arrays = dict(time_s=time, rotation_b_to_i=rotation, rate_body_rad_s=np.asarray(rates),
                  error_deg=error, command_body_nm=commands, applied_body_nm=applied)
    return report, arrays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    def read(name):
        return json.loads((args.root / "configs" / f"{name}.json").read_text(encoding="utf-8"))

    plant, sensors, config = map(read, ("attitude_truth", "attitude_sensors", "attitude_pointing_baseline"))
    specification = sensors["slew_hold"]
    if config["slew_s"] != specification["duration_s"]:
        raise ValueError("pointing and sensor reference durations differ")
    reference, audit = slew_hold_truth(plant, specification)
    args.output.mkdir(parents=True, exist_ok=False)
    summary = {"reference_audit": audit, "scenarios": {}}
    for name, scenario in config["scenarios"].items():
        summary["scenarios"][name] = {}
        for method in ("feedforward", "feedback"):
            result, arrays = run_case(plant, reference, scenario, config, method)
            if method == "feedback":
                refined, refined_arrays = run_case(plant, reference, scenario, config, method, refinement=2)
                result["refinement_peak_error_change_deg"] = float(
                    np.max(np.abs(refined_arrays["error_deg"] - arrays["error_deg"])))
                result["refinement_slew_rmse_change_deg"] = abs(refined["slew_rmse_deg"] - result["slew_rmse_deg"])
            np.savez_compressed(args.output / f"{name}-{method}.npz", **arrays)
            summary["scenarios"][name][method] = result
    for filename, value in (("config.json", config), ("summary.json", summary)):
        (args.output / filename).write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
