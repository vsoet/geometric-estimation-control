"""Frozen, serial multi-seed comparison for the simulated attitude loop."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from geometric_estimation.experiments.attitude_closed_loop import run_case
from geometric_estimation.experiments.attitude_mpc import NominalMPC
from geometric_estimation.experiments.attitude_sensors import slew_hold_truth
from geometric_estimation.experiments.attitude_ukf import interval

METHODS = ("exact", "multiplicative", "ukf")
PAIRS = (("multiplicative", "exact"), ("ukf", "exact"), ("ukf", "multiplicative"))
METRICS = ("hold_rmse_deg", "slew_rmse_deg", "terminal_error_deg", "effort_nm2_s",
           "settle_after_slew_s", "pointing_recovery_after_outage_s",
           "estimator_recovery_after_outage_s", "estimation_rmse_deg", "decision_p99_ms",
           "fallback_fraction", "late_decision_fraction")
NAMES = ("attitude_truth", "attitude_sensors", "attitude_ekf",
         "attitude_pointing_baseline", "attitude_mpc", "attitude_closed_loop",
         "attitude_closed_loop_evaluation")


def summarize(rows, scenarios, seeds):
    expected = {(s, c, m) for s in seeds for c in scenarios for m in METHODS}
    all_rows = {(row["seed"], row["case"], row["method"]): row for row in rows}
    if len(rows) != len(all_rows) or expected != all_rows.keys():
        raise ValueError("missing, duplicate, or unexpected trial key")
    output = {}
    for case in scenarios:
        cells = {m: [all_rows[s, case, m] for s in seeds] for m in METHODS}
        methods = {}
        for m, group in cells.items():
            totals = Counter()
            for row in group:
                totals.update(row["solver_fallbacks"])
            methods[m] = {
                "trials": len(group),
                "complete": sum(row["failure"] is None for row in group),
                "failed": sum(row["failure"] is not None for row in group),
                "settling_success": sum(row.get("meets_settling_gate", False) for row in group),
                "applied_limit_violations": sum(row.get("applied_limit_violations", 0) for row in group),
                "solver_fallbacks": dict(totals),
                "decisions": sum(row["controller_calls"] for row in group),
                "late_decisions": sum(row["late_decisions"] for row in group),
                "trials_with_fallback": sum(bool(row["solver_fallbacks"]) for row in group),
                "metrics": {k: interval([row[k] for row in group if row["failure"] is None
                                         and row.get(k) is not None]) for k in METRICS},
            }
        pairs = {}
        for a, b in PAIRS:
            pairs[f"{a}_minus_{b}"] = {}
            for k in METRICS:
                differences = [left[k]-right[k] for left,right in zip(cells[a],cells[b],strict=True)
                               if left["failure"] is None and right["failure"] is None
                               and left.get(k) is not None and right.get(k) is not None]
                pairs[f"{a}_minus_{b}"][k] = interval(differences)
        output[case] = dict(methods=methods, paired=pairs)
    return output


def report(summary, seeds):
    lines = ["# Milestone 6: held-out closed-loop comparison", "",
             f"{len(seeds)} fresh seeds ({seeds[0]}–{seeds[-1]}); three scenarios and three state inputs.",
             "Runs are serial and share matched random streams within a case and seed. The controller and",
             "filters retain their pilot settings. Intervals are descriptive, pointwise paired t intervals",
             "over seeds, not time ticks. Missing or failed runs remain in counts.", "",
             "| Scenario | State input | Settled | Hold RMSE (deg) | Fallback decisions | Late decisions |",
             "|---|---|---:|---:|---:|---:|"]
    for case, group in summary.items():
        for m, row in group["methods"].items():
            value = row["metrics"]["hold_rmse_deg"]["mean"]
            hold = "n/a" if value is None else f"{value:.4f}"
            lines.append(f"| {case} | {m} | {row['settling_success']}/{row['trials']} | {hold} | "
                         f"{sum(row['solver_fallbacks'].values())}/{row['decisions']} | {row['late_decisions']} |")
    lines += ["", "See summary.json for all paired contrasts and intervals, and trials.jsonl for trial-level",
              "metrics. The first held-out seed has raw trajectories and per-tick solver logs. One reference",
              "maneuver and a small number of seeds cannot establish general superiority or rare-event bounds.",
              "The timing gate discards late solutions; it is not a hard real-time guarantee.", ""]
    return "\n".join(lines)


def main():
    import casadi
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,default=Path.cwd())
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    raw={n:(args.root/"configs"/f"{n}.json").read_bytes() for n in NAMES}
    configs={n:json.loads(data) for n,data in raw.items()}
    plant,sensors,ekf,base,mpc,pilot,evaluation=[configs[n] for n in NAMES]
    seeds=evaluation["seeds"]
    if len(set(seeds)) != len(seeds) or len(seeds)<2 or pilot["seed"] in seeds:
        raise ValueError("evaluation seeds must be distinct and disjoint from the pilot")
    reference,_=slew_hold_truth(plant,sensors["slew_hold"])
    args.output.mkdir(parents=True,exist_ok=False)
    def emit(name,obj):
        (args.output/name).write_text(json.dumps(obj,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    emit("config.json",configs)
    trace_dir=args.output/"first-seed"
    trace_dir.mkdir()
    rows=[]
    started=perf_counter()
    with (args.output/"trials.jsonl").open("x",encoding="utf-8") as stream:
        for index,seed in enumerate(seeds):
            trial=dict(pilot,seed=seed)
            order=METHODS[index%3:]+METHODS[:index%3]
            for case_name,case in pilot["scenarios"].items():
                for method in order:
                    ctl=NominalMPC(plant,reference,base,mpc)
                    ctl(0,reference.rotation_b_to_i[0],reference.rate_body_rad_s[0])
                    ctl.last,ctl.records=None,[]
                    row,arrays=run_case(plant,reference,sensors,ekf,base,trial,case,method,ctl)
                    rec=ctl.records
                    fallbacks=Counter(x["fallback"] for x in rec if x["fallback"])
                    late=sum(x["decision_ms"] > mpc["deadline_ms"] for x in rec)
                    row.update(seed=seed,case=case_name,method=method,controller_calls=len(rec),
                               late_decisions=late,solver_fallbacks=dict(fallbacks),
                               fallback_fraction=sum(fallbacks.values())/len(rec) if rec else None,
                               late_decision_fraction=late/len(rec) if rec else None,
                               decision_p99_ms=float(np.percentile([x["decision_ms"] for x in rec],99))
                               if rec else None)
                    if index==0 or row["failure"] is not None:
                        key=f"{seed}-{case_name}-{method}"
                        if arrays is not None:
                            np.savez_compressed(trace_dir/f"{key}.npz",**arrays)
                        emit(f"first-seed/{key}-solver.json",rec)
                    stream.write(json.dumps(row,allow_nan=False)+"\n")
                    stream.flush()
                    rows.append(row)
            print(f"Completed seed {seed} ({index+1}/{len(seeds)})",flush=True)
    summary=summarize(rows,pilot["scenarios"],seeds)
    emit("summary.json",summary)
    (args.output/"report.md").write_text(report(summary,seeds),encoding="utf-8")
    emit("run.json",dict(seeds=seeds,rows=len(rows),cases=list(pilot["scenarios"]),
                         methods=METHODS,serial=True,casadi=casadi.__version__,
                         elapsed_s=perf_counter()-started,
                         config_sha256={n:hashlib.sha256(b).hexdigest() for n,b in raw.items()}))
    print("Evaluation complete.",flush=True)


if __name__=="__main__":
    main()
