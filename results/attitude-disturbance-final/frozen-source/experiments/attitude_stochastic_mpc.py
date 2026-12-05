"""Serial, paired scenario/nominal MPC experiment for a simulated rigid body."""
import argparse
from collections import Counter
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import platform
from time import perf_counter

import numpy as np

from geometric_estimation.experiments.attitude_closed_loop import run_case
from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth


def paths(width, horizon):
    axes = np.diag(width)
    return np.repeat(np.vstack((axes, -axes))[:, None, :], horizon, axis=1)


def write_json(path, obj):
    scratch = path.with_suffix(".tmp")
    scratch.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    scratch.replace(path)


def quantiles(values):
    return dict(zip(("median", "p95", "p99", "max"),
                    map(float, np.percentile(values, [50, 95, 99, 100]))))


def summarize(rows, raw, strata, deadline):
    result = {}
    for index, law in enumerate(strata):
        selected = [x for x in rows if x["law"] == law]
        cells = {arm: {x["seed"]: x for x in selected if x["arm"] == arm}
                 for arm in ("nominal", "scenario")}
        differences = []
        for seed in sorted(set(cells["nominal"]) & set(cells["scenario"])):
            a, b = (cells[arm][seed] for arm in cells)
            if not a["failure"] and not b["failure"]:
                if a["input_hash"] != b["input_hash"]:
                    raise ValueError("paired exogenous inputs differ")
                differences.append(b["hold_rmse_deg"] - a["hold_rmse_deg"])
        rng = np.random.default_rng(941101 + index)
        result[law] = {"successful_pairs": len(differences)}
        if differences:
            boot = rng.choice(differences, size=(10000, len(differences)), replace=True).mean(axis=1)
            result[law].update(paired_hold_change_deg=float(np.mean(differences)),
                               paired_hold_bootstrap95_deg=list(map(float, np.percentile(boot, [2.5, 97.5]))))
        for arm, cell in cells.items():
            complete = [x for x in cell.values() if not x["failure"]]
            records = [a for seed in cell for a in raw[law, seed, arm]]
            result[law][arm] = dict(
                failed=len(cell)-len(complete),
                settled=sum(x["meets_settling_gate"] for x in complete),
                slew_deg=float(np.mean([x["slew_rmse_deg"] for x in complete])) if complete else None,
                hold_deg=float(np.mean([x["hold_rmse_deg"] for x in complete])) if complete else None,
                limit_violations=sum(x["applied_limit_violations"] for x in complete),
                decisions=len(records),
                solve_ms=quantiles([a["solve_ms"] for a in records]) if records else None,
                decision_ms=quantiles([a["decision_ms"] for a in records]) if records else None,
                late=sum(a["decision_ms"] > deadline for a in records),
                fallbacks=dict(Counter(a["fallback"] for a in records if a["fallback"])))
    return result


def report(summary):
    out = ["# Scenario MPC: paired simulation results", "",
           "See [formulation and frozen protocol](../../docs/attitude_stochastic_mpc.md).",
           "Serial, warmed decisions; all recorded calls count toward the timing summaries.",
           "Tracking means are per completed run. Lower error and latency are better.", "",
           "| Load | Controller | Slew RMSE (°) | Hold RMSE (°) | Settled / failed | Solve ms median/p95/p99/max | Decision ms median/p95/p99/max | Late / total | Fallbacks |",
           "|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for law, cell in summary.items():
        for arm in ("nominal", "scenario"):
            a = cell[arm]
            fmt = lambda v: f"{v:.5f}" if v is not None else "n/a"
            timing = lambda v: "/".join(f"{x:.2f}" for x in v.values()) if v else "n/a"
            fb = ", ".join(f"{r}: {n}" for r, n in sorted(a["fallbacks"].items())) or "none"
            out.append(f"| {law} | {arm} | {fmt(a['slew_deg'])} | {fmt(a['hold_deg'])} | "
                       f"{a['settled']} / {a['failed']} | {timing(a['solve_ms'])} | "
                       f"{timing(a['decision_ms'])} | {a['late']} / {a['decisions']} | {fb} |")
    out += ["", "## Primary paired comparison", ""]
    for law, a in summary.items():
        if a["successful_pairs"]:
            low, high = a["paired_hold_bootstrap95_deg"]
            out.append(f"- {law}: scenario minus nominal hold RMSE "
                       f"{a['paired_hold_change_deg']:+.6f}° ({a['successful_pairs']} pairs; "
                       f"95% paired bootstrap interval [{low:+.6f}, {high:+.6f}]°).")
        else:
            out.append(f"- {law}: no complete pairs.")
        out.append(f"  Applied limit violations: {a['nominal']['limit_violations']} nominal, "
                   f"{a['scenario']['limit_violations']} scenario.")
    out += ["", "The small, simulated sample and machine-specific deadlines do not establish",
            "physical robustness or real-time operation. The timer detects lateness after the",
            "solve; timing-driven fallback may itself change tracking.", ""]
    return "\n".join(out)


def main():
    import casadi

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--smoke", action="store_true")
    args = p.parse_args()
    config_names = ("attitude_truth", "attitude_sensors", "attitude_ekf",
                    "attitude_pointing_baseline", "attitude_mpc", "attitude_closed_loop")
    inputs = {name: Path("configs", name+".json").read_bytes() for name in config_names}
    plant, sensors, ekf, baseline, mpc, protocol = map(json.loads, inputs.values())
    reference, _ = slew_hold_truth(plant, sensors["slew_hold"])
    base = protocol["scenarios"]["nominal_sensor"]
    half_width = (6*np.asarray(base["disturbance_half_width_nm"])).tolist()
    scenarios = paths(half_width, mpc["horizon_steps"])
    seeds = list(range(941001, 941002 if args.smoke else 941013))
    strata = ("iid",) if args.smoke else ("iid", "constant")
    root = args.output
    root.mkdir(parents=True, exist_ok=False)
    write_json(root/"config.json", dict(configs={n: json.loads(v) for n, v in inputs.items()},
               hashes={k: sha256(v).hexdigest() for k, v in inputs.items()},
               source_hashes={n: sha256(Path(__file__).with_name(n).read_bytes()).hexdigest()
                              for n in ("attitude_stochastic_mpc.py", "attitude_mpc.py", "attitude_closed_loop.py")},
               seeds=seeds, strata=strata, paths=scenarios.tolist(), half_width=half_width,
               trials=2*len(seeds)*len(strata), casadi=casadi.__version__, numpy=np.__version__,
               python=platform.python_version(), platform=platform.platform(), cpu=platform.processor()))
    # Reuse compiled problems; run one unrecorded warm-up then clear state for each trial.
    controllers = dict(nominal=NominalMPC(plant, reference, baseline, mpc),
                       scenario=NominalMPC(plant, reference, baseline, mpc, disturbance_paths=scenarios))
    start = perf_counter()
    progress = lambda: dict(started_utc=started, completed=len(rows),
                            total=2*len(seeds)*len(strata), elapsed_s=perf_counter()-start)
    started = datetime.now(timezone.utc).isoformat()
    rows, raw = [], {}
    write_json(root/"progress.json", progress())
    for i, seed in enumerate(seeds):
        for j, law in enumerate(strata):
            arms = ("nominal", "scenario") if (i+j)%2 == 0 else ("scenario", "nominal")
            case = dict(base, disturbance_half_width_nm=half_width, disturbance_temporal_model=law)
            for arm in arms:
                begin = perf_counter()
                controller = controllers[arm]
                controller.last, controller.records = None, []
                controller(0, reference.rotation_b_to_i[0], reference.rate_body_rad_s[0])
                controller.last, controller.records = None, []
                scores, arrays = run_case(plant, reference, sensors, ekf, baseline,
                                          dict(protocol, seed=seed), case, "multiplicative", controller)
                trial = f"{law}-{seed}-{arm}"
                if arrays is not None:
                    digest = sha256()
                    for key in ("external_disturbance_nm", "truth_bias", "orientation_available"):
                        digest.update(arrays[key].tobytes())
                    scores["input_hash"] = digest.hexdigest()
                    np.savez_compressed(root/(trial+".npz"), **arrays)
                raw[law, seed, arm] = controller.records
                write_json(root/(trial+"-timing.json"), controller.records)
                rows.append(dict(scores, law=law, seed=seed, arm=arm, wall_s=perf_counter()-begin))
                write_json(root/"trials.json", rows)
                write_json(root/"progress.json", dict(progress(), current=trial))
                print(f"{len(rows)}/{progress()['total']} {trial}: {rows[-1]['wall_s']:.2f}s", flush=True)
    summary = summarize(rows, raw, strata, mpc["deadline_ms"])
    write_json(root/"summary.json", summary)
    (root/"report.md").write_text(report(summary), encoding="utf-8")
    write_json(root/"progress.json", dict(progress(), finished=True))


if __name__ == "__main__":
    main()

