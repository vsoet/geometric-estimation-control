"""Replot frozen output and compare a clean-environment rerun to its reference."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from geometric_estimation.experiments.attitude_closed_loop_evaluation import summarize


TIMING_FIELDS = {"decision_p99_ms", "late_decisions", "late_decision_fraction"}
REL_TOL = 1e-8
ABS_TOL = 1e-9


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def keyed(path):
    items = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    rows = {(r["seed"], r["case"], r["method"]): r for r in items}
    if len(rows) != len(items):
        raise ValueError("duplicate evaluation key")
    return rows


def main(out, reference):
    out, reference = Path(out), Path(reference)
    fresh = out / "evaluation"
    a, b = keyed(reference / "trials.jsonl"), keyed(fresh / "trials.jsonl")
    if len(a) != 72 or a.keys() != b.keys():
        raise ValueError("frozen keys do not match")
    # Compare parsed configuration so checkout line endings cannot change the verdict.
    if read(reference / "config.json") != read(fresh / "config.json"):
        raise ValueError("frozen configuration values differ")
    ref_run, new_run = (read(folder / "run.json") for folder in (reference, fresh))
    for key, before in a.items():
        after = b[key]
        if before.keys() != after.keys():
            raise ValueError(f"trial fields differ for {key}")
        if (after["failure"] is not None or not after["meets_settling_gate"]
                or after["applied_limit_violations"] != 0):
            raise ValueError(f"trial failed the closed-loop acceptance checks: {key}")
        for field in before.keys() - TIMING_FIELDS:
            old, new = before[field], after[field]
            match = (math.isclose(old, new, rel_tol=REL_TOL, abs_tol=ABS_TOL)
                     if isinstance(old, float) and isinstance(new, (int, float)) else old == new)
            if not match:
                raise ValueError(f"trial {key} differs in {field}: {old!r} versus {new!r}")
    ref_summary = summarize(list(a.values()), ref_run["cases"], ref_run["seeds"])
    new_summary = summarize(list(b.values()), new_run["cases"], new_run["seeds"])
    if any(summary != read(folder / "summary.json") for summary, folder in
           ((ref_summary, reference), (new_summary, fresh))):
        raise ValueError("saved summary differs from trial records")
    draw_figure(ref_summary, out / "closed-loop-figure.png")
    cases = list(ref_summary)
    methods = ("exact", "multiplicative", "ukf")
    cells = [(k,m) for k in cases for m in methods]
    delta = {f"{k}/{m}": new_summary[k]["methods"][m]["metrics"]["hold_rmse_deg"]["mean"]
             - ref_summary[k]["methods"][m]["metrics"]["hold_rmse_deg"]["mean"] for k,m in cells
             if all(s[k]["methods"][m]["metrics"]["hold_rmse_deg"]["mean"] is not None
                    for s in (ref_summary,new_summary))}
    summary = dict(verified_trial_keys=len(b), verified_non_timing_trial_rows=len(b),
                   config_values_match=True,
                   raw_config_hashes_match=ref_run["config_sha256"] == new_run["config_sha256"],
                   relative_tolerance=REL_TOL, absolute_tolerance=ABS_TOL,
                   rerun_completed=sum(r["failure"] is None for r in b.values()),
                   rerun_settled=sum(r.get("meets_settling_gate",False) for r in b.values()),
                   rerun_applied_limit_violations=sum(r.get("applied_limit_violations",0) for r in b.values()),
                   same_fallback_counts=sum(a[k]["solver_fallbacks"]==b[k]["solver_fallbacks"] for k in a),
                   reference_late_decisions=sum(r["late_decisions"] for r in a.values()),
                   rerun_late_decisions=sum(r["late_decisions"] for r in b.values()),
                   hold_rmse_cell_mean_change_deg=delta,
                   max_abs_cell_mean_change_deg=max((abs(v) for v in delta.values()),default=None))
    (out/"comparison.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(summary,indent=2))


def draw_figure(ref_summary, output):
    cases = list(ref_summary)
    methods = ("exact","multiplicative","ukf")
    labels = ("True state","Multiplicative EKF","UKF")
    widths = .23
    fig, axes = plt.subplots(1,2,figsize=(10,4.2),layout="constrained")
    x = np.arange(len(cases))
    for j,(method,label) in enumerate(zip(methods,labels,strict=True)):
        rows=[ref_summary[k]["methods"][method] for k in cases]
        axes[0].bar(x+(j-1)*widths,[r["metrics"]["hold_rmse_deg"]["mean"] for r in rows],widths,label=label)
        axes[1].bar(x+(j-1)*widths,[100*sum(r["solver_fallbacks"].values())/r["decisions"] for r in rows],
                    widths,label=label)
    for ax, title, ylabel in zip(axes,("Pointing accuracy","Solver fallback"),
                                 ("Mean hold RMSE (degrees)","Percent of controller decisions"),strict=True):
        ax.set_title(title)
        ax.set_ylabel(ylabel)
        ax.set_xticks(x,("Nominal","Slew outage","Bias mismatch"))
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y",alpha=.18)
    axes[0].legend(frameon=False)
    fig.suptitle("Frozen closed-loop comparison · eight paired seeds")
    fig.savefig(output,dpi=180)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("--plot-only", action="store_true", help="regenerate the figure from archived trials")
    args = parser.parse_args()
    if args.plot_only:
        reference = args.reference
        run = read(reference / "run.json")
        summary = summarize(list(keyed(reference / "trials.jsonl").values()), run["cases"], run["seeds"])
        args.output.mkdir(parents=True, exist_ok=True)
        draw_figure(summary, args.output / "closed-loop-figure.png")
    else:
        main(args.output, args.reference)
