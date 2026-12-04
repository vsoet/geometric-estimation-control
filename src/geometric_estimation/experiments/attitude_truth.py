"""Generate a paired step-refinement study and a replayable open-loop trajectory."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from scipy.integrate import solve_ivp

from geometric_estimation.experiments.torus_demo import _provenance
from geometric_estimation.geometry.so3 import exp_so3, hat
from geometric_estimation.models.rigid_body import simulate_rigid_body


def _count(value, name):
    if type(value) is not int or value < 1:
        raise ValueError(f"{name} must be a positive integer")
    return value


def sampled_inputs(config):
    n = _count(config["control_intervals"], "control_intervals")
    t = np.arange(n)[:, None] * config["control_period_s"]

    def vector(name):
        v = np.asarray(config[name], dtype=float)
        if v.shape != (3,) or not np.isfinite(v).all():
            raise ValueError(f"{name} requires three finite real entries")
        return v

    command = vector("command_amplitude_nm") * np.sin(
        t * vector("command_frequency_rad_s") + vector("command_phase_rad"))
    width = vector("disturbance_half_width_nm")
    if np.any(width < 0):
        raise ValueError("disturbance half-width must be nonnegative")
    rng = np.random.Generator(np.random.PCG64(config["seed"]))
    return command, rng.uniform(-1, 1, size=(n, 3)) * width


def momentum_reference(j, r0, w0, total_torques, period, samples):
    """Adaptive reference in (R, inertial momentum), restarted at each input jump."""
    y = np.r_[r0.ravel(), r0 @ j @ w0]
    times = period * (np.arange(1, samples + 1) / samples)
    history = [y[None, :]]
    for torque in total_torques:
        def rhs(t, state):
            r = state[:9].reshape(3, 3)
            w = np.linalg.solve(j, r.T @ state[9:])
            return np.r_[(r @ hat(w)).ravel(), r @ torque]
        sol = solve_ivp(rhs, (0., period), y, method="DOP853", t_eval=times,
                        rtol=1e-12, atol=1e-14)
        if not sol.success:
            raise RuntimeError(sol.message)
        history.append(sol.y.T)
        y = sol.y[:, -1]
    state = np.concatenate(history)
    r = state[:, :9].reshape(-1, 3, 3)
    body_momentum = (r.transpose(0, 2, 1) @ state[:, 9:, None])[:, :, 0]
    return r, np.linalg.solve(j, body_momentum.T).T


def _group_defects(r):
    orthogonality = np.linalg.norm(r.transpose(0, 2, 1) @ r - np.eye(3), axis=(1, 2))
    return {"orthogonality_fro_max": float(orthogonality.max()),
            "determinant_abs_max": float(np.max(np.abs(np.linalg.det(r) - 1)))}


def _errors(r, w, other_r, other_w):
    q = r.transpose(0, 2, 1) @ other_r
    skew = (q - q.transpose(0, 2, 1)) / 2
    sine = np.linalg.norm(skew[:, (2, 0, 1), (1, 2, 0)], axis=1)
    angles = np.arctan2(sine, (np.trace(q, axis1=1, axis2=2) - 1) / 2)
    rate = np.linalg.norm(w - other_w, axis=1)
    return {"attitude_rms_rad": float(np.sqrt(np.mean(angles**2))),
            "attitude_max_rad": float(angles.max()),
            "rate_rms_rad_s": float(np.sqrt(np.mean(rate**2))),
            "rate_max_rad_s": float(rate.max())}


def _plot(path, truth, rows):
    from matplotlib.figure import Figure
    fig = Figure(figsize=(8, 8), layout="constrained")
    rates, torque, convergence = fig.subplots(3)
    rates.plot(truth.time_s, truth.rate_body_rad_s, label=["x", "y", "z"])
    rates.set(xlabel="Time (s)", ylabel="Body rate (rad/s)")
    rates.legend(ncols=3)
    for field, label in [(truth.command_body_nm, "Requested"),
                         (truth.applied_body_nm, "Applied"), (truth.disturbance_body_nm, "Disturbance")]:
        torque.stairs(field[:, 0], np.r_[truth.input_time_s, truth.time_s[-1]],
                      baseline=None, label=label)
    torque.set(xlabel="Time (s)", ylabel="Body x torque (N m)")
    torque.legend(ncols=3)
    convergence.loglog([r["step_s"] for r in rows], [r["attitude_max_rad"] for r in rows], "o-")
    convergence.set(xlabel="Truth step (s)", ylabel="Peak angle difference (rad)",
                    title="Agreement with the inertial-momentum reference")
    convergence.grid(True, which="both", alpha=0.25)
    fig.savefig(path, dpi=150)


def run(config, output):
    output = Path(output)
    if output.exists():
        raise FileExistsError(output)
    selected = _count(config["truth_substeps_per_interval"], "truth_substeps_per_interval")
    audit = _count(config["audit_samples_per_interval"], "audit_samples_per_interval")
    if selected % (4 * audit):
        raise ValueError("truth_substeps_per_interval must be divisible by 4 * audit_samples_per_interval")
    for name in ("max_attitude_difference_rad", "max_rate_difference_rad_s", "max_group_defect"):
        if not np.isfinite(config[name]) or config[name] <= 0:
            raise ValueError(f"{name} must be positive and finite")
    command, disturbance = sampled_inputs(config)
    j = np.asarray(config["inertia_kg_m2"], dtype=float)
    r0 = exp_so3(config["initial_rotation_vector_rad"])
    w0 = np.asarray(config["initial_rate_rad_s"], dtype=float)
    period = config["control_period_s"]
    trajectories = {n: simulate_rigid_body(j, r0, w0, command, disturbance,
                                            config["axis_limits_nm"], period, n)
                    for n in (selected // 4, selected // 2, selected, 2 * selected)}
    truth = trajectories[selected]
    ref_r, ref_w = momentum_reference(j, r0, w0, truth.applied_body_nm + disturbance, period, audit)
    rows = []
    for n, path in trajectories.items():
        stride = n // audit
        rows.append({"substeps": n, "step_s": period / n,
                     **_errors(path.rotation_b_to_i[::stride], path.rate_body_rad_s[::stride], ref_r, ref_w),
                     **_group_defects(path.rotation_b_to_i)})
    finer = trajectories[2 * selected]
    paired = _errors(truth.rotation_b_to_i, truth.rate_body_rad_s,
                     finer.rotation_b_to_i[::2], finer.rate_body_rad_s[::2])
    reference_defects = _group_defects(ref_r)
    group_ok = all(max(r["orthogonality_fro_max"], r["determinant_abs_max"]) < config["max_group_defect"]
                   for r in [*rows, reference_defects])
    selected_ref = next(r for r in rows if r["substeps"] == selected)
    pass_budget = all(row["attitude_max_rad"] < config["max_attitude_difference_rad"]
                      and row["rate_max_rad_s"] < config["max_rate_difference_rad_s"]
                      for row in (paired, selected_ref))
    metrics = {"reference_method": "DOP853 in (R, inertial angular momentum)",
               "reference_rtol": 1e-12, "reference_atol": 1e-14,
               "audit_states": len(ref_w), "saved_states": len(truth.time_s),
               "clipped_intervals_per_axis": (truth.command_body_nm != truth.applied_body_nm).sum(axis=0).tolist(),
               "versus_reference_on_audit_grid": rows, "reference_group_defects": reference_defects,
               "selected_vs_half_step_on_saved_grid": paired, "group_checks_passed": group_ok,
               "error_budgets_passed": pass_budget}
    provenance = _provenance(Path(__file__).resolve().parents[3])
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        bundle = Path(temp) / "bundle"
        bundle.mkdir()
        np.savez_compressed(bundle / "truth.npz", **asdict(truth))
        for name, data in [("config", config), ("metrics", metrics), ("provenance", provenance)]:
            (bundle / f"{name}.json").write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        _plot(bundle / "diagnostic.png", truth, rows)
        bundle.rename(output)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    metrics = run(json.loads(args.config.read_text(encoding="utf-8")), args.output)
    print(json.dumps(metrics["selected_vs_half_step_on_saved_grid"], indent=2))
    if not (metrics["group_checks_passed"] and metrics["error_budgets_passed"]):
        parser.exit(1, "Truth verification failed. See metrics.json.\n")


if __name__ == "__main__":
    main()
