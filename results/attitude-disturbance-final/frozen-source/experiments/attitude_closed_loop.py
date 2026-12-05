"""Paired simulation of true-state and sensor-estimated feedback."""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.experiments.attitude_ukf import recovery
from geometric_estimation.filters.attitude import AttitudeEKF, FilterFailure
from geometric_estimation.filters.attitude_ukf import AttitudeUKF
from geometric_estimation.geometry.so3 import exp_so3
from geometric_estimation.models.rigid_body import simulate_rigid_body


def streams(seed, samples, controls, sensors, case):
    def draws(key, rows):
        rng = np.random.Generator(np.random.PCG64(np.random.SeedSequence(seed, spawn_key=(key,))))
        return rng.standard_normal((rows, 3))

    bias = np.empty((samples, 3))
    bias[0] = (np.asarray(sensors["initial_bias_mean_rad_s"])
               + draws(0, 1)[0] * sensors["initial_bias_std_rad_s"])
    bias[1:] = (draws(1, samples-1) * np.asarray(sensors["bias_increment_std_rad_s"])
                * case["bias_multiplier"])
    np.cumsum(bias, axis=0, out=bias)
    gyro_noise = draws(2, samples) * sensors["gyro_std_rad_s"]
    orientation_noise = draws(3, samples) * sensors["orientation_std_rad"]
    rng = np.random.Generator(np.random.PCG64(np.random.SeedSequence(seed, spawn_key=(4,))))
    temporal_model = case.get("disturbance_temporal_model", "iid")
    if temporal_model not in ("iid", "constant"):
        raise ValueError("unknown disturbance temporal model")
    torque = rng.uniform(-1, 1, (1 if temporal_model == "constant" else controls, 3))
    torque = np.broadcast_to(torque * case["disturbance_half_width_nm"], (controls, 3)).copy()
    return bias, gyro_noise, orientation_noise, torque


def observation(rotation, rate, bias, gyro_noise, orientation_noise, available):
    return rate + bias + gyro_noise, rotation @ exp_so3(orientation_noise) if available else None


def angle_deg(first, second):
    relative = np.swapaxes(first, -1, -2) @ second
    return np.rad2deg(Rotation.from_matrix(relative).magnitude())


def run_case(plant, reference, sensors, ekf, baseline, protocol, case, method, controller):
    dt, steps, count = (plant["control_period_s"], plant["truth_substeps_per_interval"],
                        plant["control_intervals"])
    hz, ohz, truth_hz = (sensors["gyro_hz"], sensors["orientation_hz"], sensors["truth_hz"])
    control_stride = round(hz * dt)
    if (control_stride < 1 or abs(control_stride - hz * dt) > 1e-12 or steps % control_stride
            or hz % ohz or truth_hz % hz or steps != round(dt * truth_hz)
            or sensors["orientation_phase_ticks"] != 0):
        raise ValueError("pilot requires aligned control, truth and sensor grids")
    end = count * control_stride
    time = np.arange(end+1) / hz
    orient_stride = hz // ohz
    outage_s = case["outage_s"]
    outage = tuple(round(t * hz) for t in outage_s) if outage_s else None
    if outage and not (0 <= outage[0] < outage[1] <= end
                       and outage[0] % orient_stride == outage[1] % orient_stride == 0):
        raise ValueError("outage endpoints must lie on the orientation grid")
    bias, gyro_noise, orient_noise, disturbance = streams(protocol["seed"], end+1, count, sensors, case)
    rotation = reference.rotation_b_to_i[0] @ exp_so3(np.deg2rad(case["initial_error_deg"]))
    rate = np.asarray(case["initial_rate_rad_s"], dtype=float)
    limits = np.asarray(plant["axis_limits_nm"])
    if method not in ("exact", "multiplicative", "ukf"):
        raise ValueError("unknown feedback source")
    filter_ = (AttitudeUKF(ekf) if method == "ukf" else AttitudeEKF(method, ekf)
               if method == "multiplicative" else None)
    truth_r, truth_w, estimated_r, estimated_w, estimated_b = [], [], [], [], []
    commands, applied, gyro_log, orient_log, orient_mask = [], [], [], [], []
    torque = np.zeros(3)
    for tick, t in enumerate(time):
        truth_r.append(rotation)
        truth_w.append(rate)
        available = tick % orient_stride == 0 and not (outage and outage[0] <= tick < outage[1])
        gyro, orient = observation(rotation, rate, bias[tick], gyro_noise[tick], orient_noise[tick], available)
        gyro_log.append(gyro)
        orient_log.append(orient if available else np.full((3, 3), np.nan))
        orient_mask.append(available)
        if filter_ is not None:
            try:
                if tick:
                    filter_.predict(torque, 1/hz, bias_tick=True)
                filter_.update(gyro, orient)
                state_r, state_w, state_b = filter_.mean.rotation(), filter_.mean.rate, filter_.mean.bias
                if not np.isfinite(np.r_[state_r.ravel(), state_w, state_b]).all():
                    raise FilterFailure("nonfinite state estimate")
            except (ArithmeticError, ValueError, np.linalg.LinAlgError) as exc:
                return {"failure": {"tick": tick, "time_s": float(t), "reason": str(exc)}}, None
            estimated_r.append(state_r.copy())
            estimated_w.append(state_w.copy())
            estimated_b.append(state_b.copy())
        else:
            state_r, state_w = rotation, rate
        if tick == end:
            break
        control = tick // control_stride
        if tick % control_stride == 0:
            command = controller(control, state_r, state_w)
            torque = np.clip(command, -limits, limits)
            commands.append(command)
            applied.append(torque)
        advance = simulate_rigid_body(plant["inertia_kg_m2"], rotation, rate, [torque],
                                      [disturbance[control]], limits, 1/hz, steps//control_stride)
        rotation, rate = advance.rotation_b_to_i[-1], advance.rate_body_rad_s[-1]

    truth_r, truth_w = np.asarray(truth_r), np.asarray(truth_w)
    reference_r = reference.rotation_b_to_i[::steps//control_stride]
    error = angle_deg(truth_r, reference_r)
    commands, applied = np.asarray(commands), np.asarray(applied)
    slew = round(baseline["slew_s"] * hz)
    settle = recovery(np.arange(end+1), error, slew, hz, baseline["settle_band_deg"],
                      baseline["settle_dwell_s"])
    rms = lambda a: float(np.sqrt(np.mean(np.asarray(a)**2)))
    summary = dict(failure=None, slew_rmse_deg=rms(error[:slew+1]), hold_rmse_deg=rms(error[slew:]),
                   terminal_error_deg=float(error[-1]), settle_after_slew_s=settle,
                   meets_settling_gate=settle is not None and settle <= baseline["settle_deadline_s"],
                   applied_limit_violations=int(np.any(np.abs(applied) > limits, axis=1).sum()),
                   effort_nm2_s=float(dt*np.sum(applied**2)), orientation_samples=int(sum(orient_mask)))
    if outage:
        summary["pointing_recovery_after_outage_s"] = recovery(
            np.arange(end+1), error, outage[1], hz,
            protocol["outage_recovery_band_deg"], protocol["outage_recovery_dwell_s"])
    arrays = dict(time_s=time, truth_rotation=truth_r, truth_rate=truth_w, truth_bias=bias,
                  pointing_error_deg=error, command_nm=commands, applied_nm=applied,
                  external_disturbance_nm=disturbance, gyro_rad_s=np.asarray(gyro_log),
                  orientation_b_to_i=np.asarray(orient_log), orientation_available=np.asarray(orient_mask))
    if filter_ is not None:
        state_r, state_w, state_b = map(np.asarray, (estimated_r, estimated_w, estimated_b))
        est_error = angle_deg(truth_r, state_r)
        summary.update(estimation_rmse_deg=rms(est_error),
                       rate_rmse_rad_s=rms(np.linalg.norm(state_w-truth_w, axis=1)),
                       bias_rmse_rad_s=rms(np.linalg.norm(state_b-bias, axis=1)))
        if outage:
            summary["estimator_recovery_after_outage_s"] = recovery(
                np.arange(end+1), est_error, outage[1], hz,
                protocol["outage_recovery_band_deg"], protocol["outage_recovery_dwell_s"])
        arrays.update(estimate_rotation=state_r, estimate_rate=state_w, estimate_bias=state_b)
    return summary, arrays


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    names = ("attitude_truth", "attitude_sensors", "attitude_ekf",
             "attitude_pointing_baseline", "attitude_mpc", "attitude_closed_loop")
    configs = {n: json.loads((args.root / "configs" / f"{n}.json").read_text(encoding="utf-8")) for n in names}
    plant, sensors, ekf, baseline, mpc, protocol = [configs[n] for n in names]
    reference, _ = slew_hold_truth(plant, sensors["slew_hold"])
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/"config.json").write_text(json.dumps(configs, indent=2)+"\n", encoding="utf-8")
    result = {}
    for case_name, case in protocol["scenarios"].items():
        result[case_name] = {}
        for method in ("exact", "multiplicative", "ukf"):
            controller = NominalMPC(plant, reference, baseline, mpc)
            controller(0, reference.rotation_b_to_i[0], reference.rate_body_rad_s[0])
            controller.last, controller.records = None, []
            summary, arrays = run_case(plant, reference, sensors, ekf, baseline, protocol, case,
                                       method, controller)
            records = controller.records
            summary.update(controller_calls=len(records),
                           solver_fallbacks=dict(Counter(a["fallback"] for a in records if a["fallback"])),
                           decision_p99_ms=float(np.percentile([a["decision_ms"] for a in records], 99))
                           if records else None)
            result[case_name][method] = summary
            key = f"{case_name}-{method}"
            if arrays is not None:
                np.savez_compressed(args.output / f"{key}.npz", **arrays)
            (args.output / f"{key}-solver.json").write_text(json.dumps(records, indent=2)+"\n", encoding="utf-8")
            (args.output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n",
                                                       encoding="utf-8")
            print(key, json.dumps(summary, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
